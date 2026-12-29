"""Host-side parser for the FYP_RADAR USB CDC packet stream. Must match firmware_v2/src/protocol.h.

Header (little-endian, 20 B): magic u32 'FYPR'=0x52505946, type u8, version u8, flags u16,
seq u32 (per type), t_us u32 (shared MCU TIM2 1 MHz), length u32; then payload; then CRC32 (zlib) over header+payload.
"""

import re
import struct
import zlib

import serial
from serial.tools import list_ports

MAGIC = 0x52505946
MAGIC_BYTES = struct.pack("<I", MAGIC)
HDR = struct.Struct("<IBBHIII")
TYPES = {1: "heartbeat", 2: "log", 3: "radar", 4: "ppg", 5: "imu", 6: "flash"}
USB_VID, USB_PID = 0x0483, 0x5740
MAX_PAYLOAD = 256 * 1024

# ---- PKT_HEARTBEAT payload ----
HB = struct.Struct("<IIIBBH7III")  # hb_payload_t (PKT_TYPE_COUNT = 7 dropped counters)


# ---- USB CDC port ----
def find_port():
    """Find the board's USB CDC port by VID/PID.

    Returns:
        (device, serial_number) of the first matching port, or (None, None) if there is none.
    """
    for p in list_ports.comports():
        if p.vid == USB_VID and p.pid == USB_PID:
            return p.device, p.serial_number
    return None, None


def open_port(port=None):
    """Open the board's CDC port (auto-detected when port is None) with DTR raised.

    Returns:
        The open serial.Serial (50 ms read timeout).

    Raises:
        IOError: if port is None and no board is found.
    """
    if port is None:
        port, _ = find_port()
        if port is None:
            raise IOError("FYP Radar Board (USB 0483:5740) not found - is the firmware running and USB-C connected?")
    s = serial.Serial(port, timeout=0.05)  # baud is irrelevant for CDC; pyserial raises DTR on open
    s.dtr = True
    return s


class Parser:
    """Incremental packet parser: feed raw bytes, get (type, seq, t_us, payload) tuples back.

    Tracks CRC errors, resync bytes, per-type packet counts and per-type sequence gaps.
    """

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.resync_bytes = 0
        self.last_seq = {}
        self.gaps = {}
        self.counts = {}

    def feed(self, data):
        """Append data to the buffer and return every complete packet with a valid CRC.

        Bytes in front of a magic are dropped and counted in resync_bytes. A header with an oversized length or a
        packet with a bad CRC is skipped by dropping one byte and searching again.

        Returns:
            List of (type, seq, t_us, payload) tuples, possibly empty.
        """
        self.buf += data
        out = []
        while True:
            i = self.buf.find(MAGIC_BYTES)
            if i < 0:
                # no magic: drop all but the last 3 bytes (they may be the start of a magic)
                keep = len(self.buf) - 3 if len(self.buf) > 3 else 0
                self.resync_bytes += keep
                del self.buf[:keep]
                break
            if i:
                self.resync_bytes += i
                del self.buf[:i]
            if len(self.buf) < HDR.size:
                break
            magic, typ, ver, flags, seq, t_us, length = HDR.unpack_from(self.buf)
            if length > MAX_PAYLOAD:
                del self.buf[:1]
                self.resync_bytes += 1
                continue
            total = HDR.size + length + 4
            if len(self.buf) < total:
                break
            body = bytes(self.buf[: HDR.size + length])
            crc = struct.unpack_from("<I", self.buf, HDR.size + length)[0]
            if zlib.crc32(body) & 0xFFFFFFFF != crc:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            del self.buf[:total]
            if typ in self.last_seq and seq != (self.last_seq[typ] + 1) & 0xFFFFFFFF:
                self.gaps[typ] = self.gaps.get(typ, 0) + ((seq - self.last_seq[typ] - 1) & 0xFFFFFFFF)
            self.last_seq[typ] = seq
            self.counts[typ] = self.counts.get(typ, 0) + 1
            out.append((typ, seq, t_us, body[HDR.size :]))
        return out


class Unwrap32:
    """Unwrap the 32-bit microsecond counter into a monotonically increasing 64-bit value."""

    def __init__(self):
        self.last = None
        self.hi = 0

    def __call__(self, v):
        """Return v extended to 64 bits; a backward step of more than 2^31 counts as a wrap."""
        if self.last is not None and v < self.last and self.last - v > 0x80000000:
            self.hi += 1 << 32
        self.last = v
        return self.hi + v


# ---- PKT_RADAR (firmware_v2/src/radar.h radar_frame_hdr_t, 24 B) ----
import numpy as np  # noqa: E402

RADAR_HDR = struct.Struct("<IHHHBBIII")
RADAR_FLAG_FIFO_OU_ERR, RADAR_FLAG_SPI_ERR = 0x01, 0x02


def parse_radar(payload):
    """Split a PKT_RADAR payload.

    Returns:
        (hdr dict, gsr0, raw FIFO bytes): gsr0 is the byte right after the 24 B header; the raw FIFO data starts
        4 bytes after the header and is 3 * hdr["words"] bytes long.
    """
    f = RADAR_HDR.unpack_from(payload)
    hdr = dict(
        zip(
            ("frame_idx", "cfg_id", "n_samples", "n_chirps", "rx_mask", "flags", "words", "fstat", "read_latency_us"), f
        )
    )
    gsr0 = payload[RADAR_HDR.size]
    raw = payload[RADAR_HDR.size + 4 : RADAR_HDR.size + 4 + 3 * hdr["words"]]
    return hdr, gsr0, raw


def deinterleave(raw, n_samples, n_chirps, n_rx):
    """Convert FIFO bytes to a uint16 array (rx, chirps, samples), the Infineon GUI radar.npy layout per frame.

    FIFO word = 24 bit MSB first = two 12-bit samples (DS §5.2). With several RX the samples are interleaved
    RX1,RX2,RX3 per sampling instant (DS Fig. 42 mode 3 / Fig. 58), chirp after chirp.
    """
    b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3).astype(np.uint16)
    s = np.empty(b.shape[0] * 2, dtype=np.uint16)
    s[0::2] = (b[:, 0] << 4) | (b[:, 1] >> 4)
    s[1::2] = ((b[:, 1] & 0x0F) << 8) | b[:, 2]
    return s.reshape(n_chirps, n_samples, n_rx).transpose(2, 0, 1)


# ---- PKT_PPG (firmware_v2/src/ppg.h ppg_pkt_hdr_t, 20 B) ----
PPG_HDR = struct.Struct("<IHBBHBBII")
PPG_FS_POS = (1 << 19) - 1  # MAX86174 20-bit two's complement positive full scale (524287)


def parse_ppg(payload):
    """Split a PKT_PPG payload into its header and decoded FIFO samples.

    FIFO word = tag[23:20] + data[19:0] two's complement (MAX86174 DS p.29-30).
    Tag 0 = MEAS1 PPG1, 6 = MEAS1 PPG2, 0xD ALC overflow, 0xE exposure overflow.

    Returns:
        (hdr dict, tags uint8[n], values int32[n]).
    """
    f = PPG_HDR.unpack_from(payload)
    hdr = dict(
        zip(
            (
                "frame_idx",
                "n_samples",
                "status1",
                "status2",
                "fifo_count",
                "ovf",
                "flags",
                "int_t_us",
                "read_latency_us",
            ),
            f,
        )
    )
    raw = np.frombuffer(payload, dtype=np.uint8, count=3 * hdr["n_samples"], offset=PPG_HDR.size).reshape(-1, 3)
    raw = raw.astype(np.int32)
    tags = (raw[:, 0] >> 4).astype(np.uint8)
    v = ((raw[:, 0] & 0x0F) << 16) | (raw[:, 1] << 8) | raw[:, 2]
    v = np.where(v & 0x80000, v - (1 << 20), v).astype(np.int32)
    return hdr, tags, v


# ---- host -> device commands (firmware_v2/src/cmd.h) ----
CMD_INFO, CMD_PPG_CFG, CMD_BOOTLOADER = 0x40, 0x41, 0x42
_cmd_seq = [0]  # sequence number of the last command sent (module-wide)


def make_cmd(ctype, payload=b""):
    """Build a host -> device command packet of type ctype.

    Same framing as device packets: header + payload + zlib CRC32 (header version 1, t_us 0).
    """
    _cmd_seq[0] += 1
    body = HDR.pack(MAGIC, ctype, 1, 0, _cmd_seq[0], 0, len(payload)) + payload
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)


PPG_ADC_UA = (4, 8, 16, 32)  # MEASx_PPGy_ADC_RGE 0..3 (DS p.64)
PPG_TINT_US = (14.6, 29.2, 58.6, 117.1)  # MEASx_TINT 0..3 (DS p.63)


def ppg_cfg_payload(led_ma=4.0, adc_ua=32, tint_us=117.1, fps=64):
    """Build the 5 B "<HBBB" CMD_PPG_CFG payload (bring-up format: fr_clk_div, led_pa, adc_rge, tint).

    LED1 current in 0.125 mA steps (32 mA range, DS p.66); frame rate = 32768 / FR_CLK_DIV (DS p.22).
    adc_ua must be one of PPG_ADC_UA; tint_us is rounded to the nearest PPG_TINT_US entry.

    Raises:
        ValueError: if the LED current is outside 0..31.875 mA or adc_ua is not in PPG_ADC_UA.
    """
    led_pa = int(round(led_ma / 0.125))
    if not 0 <= led_pa <= 255:
        raise ValueError("LED current must be 0..31.875 mA (32 mA range)")
    adc = PPG_ADC_UA.index(adc_ua)
    tint = min(range(4), key=lambda i: abs(PPG_TINT_US[i] - tint_us))
    div = int(round(32768 / fps))
    return struct.pack("<HBBB", div, led_pa, adc, tint)


# CMD_PPG_CFG version 2 (firmware_v2 2.2.0, src/ppg.h ppg_cfg_t): every field is a register code. Order = the
# firmware struct order; the defaults are firmware_v2 src/app_config.h APP_PPG_* (keep them in step).
PPG_CFG_FIELDS = (  # name, max code, default
    ("fr_clk_div", 32766, 164),
    ("led_pa", 255, 128),
    ("led_rge", 3, 0),
    ("adc_rge1", 3, 1),
    ("adc_rge2", 3, 1),
    ("tint", 3, 3),
    ("n_exp", 7, 0),
    ("dac1", 7, 0),
    ("dac2", 7, 0),
    ("alc_dis", 1, 0),
    ("fdm", 1, 0),
    ("led_settle", 3, 1),
    ("pd_settle", 7, 1),
    ("filt", 255, 0),
    ("sinc3", 1, 0),
    ("amb", 1, 0),
)
PPG_CFG_DEFAULTS = {n: d for n, _, d in PPG_CFG_FIELDS}
PPG_CFG_ALIASES = {"fr_div": "fr_clk_div", "nexp": "n_exp"}  # names used in the firmware log lines


def ppg_cfg_v2(**fields):
    """Return the full version-2 PPG config dict: PPG_CFG_DEFAULTS overridden by fields.

    Field names may use PPG_CFG_ALIASES; string values are parsed with int(v, 0) (so "0x10" works).

    Raises:
        ValueError: on unknown names, out-of-range codes or filt bit 6 set.
    """
    c = dict(PPG_CFG_DEFAULTS)
    for k, v in fields.items():
        k = PPG_CFG_ALIASES.get(k, k)
        if k not in c:
            raise ValueError(f"unknown PPG field {k!r} (known: {', '.join(c)})")
        c[k] = int(v, 0) if isinstance(v, str) else int(v)
    for n, mx, _ in PPG_CFG_FIELDS:
        lo = 16 if n == "fr_clk_div" else 0
        if not lo <= c[n] <= mx:
            raise ValueError(f"PPG field {n}={c[n]} out of range {lo}..{mx}")
    if c["filt"] & 0x40:
        raise ValueError("PPG filt bit 6 is not defined (register 0x14)")
    return c


def ppg_cfg_v2_payload(**fields):
    """Build the 18 B "<BH15B" CMD_PPG_CFG payload: version 2, fr_clk_div, then the 15 byte fields (cmd.c)."""
    c = ppg_cfg_v2(**fields)
    return struct.pack("<BH15B", 2, c["fr_clk_div"], *(c[n] for n, _, _ in PPG_CFG_FIELDS[1:]))


def ppg_samples_per_frame(cfg):
    """Return the FIFO samples per PPG frame for a config dict: 4 when amb is set, otherwise 2."""
    return 4 if int(cfg.get("amb", 0)) else 2


# ---- PKT_IMU (firmware_v2/src/imu.h imu_pkt_t, 28 B) ----
IMU_PKT = struct.Struct("<III6hhBBI")


def parse_imu(payload):
    """Split a PKT_IMU payload into (hdr dict, [ax, ay, az, gx, gy, gz] raw int16).

    Scales: +-4 g 8192 LSB/g, +-500 dps 65.536 LSB/dps, temp degC = temp/512 + 23,
    sensortime 39.0625 us/LSB (Bosch bmi2_defs.h).
    """
    f = IMU_PKT.unpack_from(payload)
    hdr = {"idx": f[0], "int_t_us": f[1], "sensortime": f[2], "temp": f[9], "flags": f[10], "read_latency_us": f[12]}
    return hdr, list(f[3:9])


# ---- flash recorder (firmware_v2/src/cmd.h, flashlog.h) ----
CMD_FLASH_INFO, CMD_FLASH_TEST, CMD_REC_START, CMD_REC_STOP, CMD_FLASH_DUMP = 0x43, 0x44, 0x45, 0x46, 0x47
FLASH_HDR = struct.Struct("<IBBH")  # page, sr3, flags, len (+ data)
CMD_STATUS = 0x48  # firmware v1
CMD_SESSION = 0x4A  # firmware v2: start a battery session now (bench test, ends in PC mode)
CMD_TAP = 0x4B  # firmware v2: virtual tap gesture (bench test, logged as virtual)
CMD_FLASH_ERASE, CMD_FLASH_ERASE_KEY = 0x49, 0x53415245  # payload <II key, end_block
REC_RADAR, REC_PPG, REC_IMU = 0x1, 0x2, 0x4  # firmware_v2 2.2.0: CMD_REC_START payload <II seconds, sensors
REC_SENSORS = {"radar": REC_RADAR, "ppg": REC_PPG, "imu": REC_IMU}


def rec_sensor_mask(text):
    """Convert a sensor list such as "ppg+imu", "radar,ppg,imu" or "all" to a REC_* mask.

    "" / "default" (or None) -> 0 (= the firmware's app_config.h set). Separators: + , | or space.

    Raises:
        ValueError: on an unknown sensor name.
    """
    t = (text or "").strip().lower()
    if t in ("", "default"):
        return 0
    if t == "all":
        return REC_RADAR | REC_PPG | REC_IMU
    m = 0
    for part in re.split(r"[+,| ]+", t):
        if part not in REC_SENSORS:
            raise ValueError(f"unknown sensor {part!r} (radar, ppg, imu, all, default)")
        m |= REC_SENSORS[part]
    return m
