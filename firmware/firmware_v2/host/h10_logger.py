"""Connect to a Polar H10 over Bluetooth LE from the PC and log heart rate, ECG and accelerometer.

  pip install bleak
  python host/h10_logger.py --scan                  list BLE devices nearby
  python host/h10_logger.py                         connect to the first "Polar H10", log until Ctrl+C
  python host/h10_logger.py --name 1A2B3C4D -t 900  pick one strap by its ID, stop after 15 min
  python host/h10_logger.py --no-acc / --no-ecg     HR only (or one stream fewer)
  (background run: create an empty file named STOP in the output folder for a clean stop)

Replaces the Polar Sensor Logger phone app for the H10 side of a session. Output (default captures/h10_<time>/):
  H10_<time>_ECG.txt  ';' separated: Phone timestamp; sensor timestamp [ns]; ecg [uV]        (130 Hz)
  H10_<time>_ACC.txt  ';' separated: Phone timestamp; sensor timestamp [ns]; X/Y/Z [mg]      (200 Hz, +-8 g)
  H10_<time>_HR.txt   ';' separated: Phone timestamp; HR [bpm]; RR-interval [ms]
Same columns as the Polar Sensor Logger export, so host/sync_h10.py takes them unchanged (--acc / --ecg).
"Phone timestamp" is the PC clock when the BLE packet arrived; "sensor timestamp" is the H10's own clock.

Before connecting: wet the electrodes and wear the strap (the H10 sleeps when off the body), and disconnect the
phone apps. The H10 serves only a couple of BLE connections, and only one client at a time can stream ECG/ACC.
For ECG/ACC the script removes the stored Windows pairing and pairs fresh on every run (see h10_connection).
"""

import argparse
import asyncio
import contextlib
import datetime as dt
import os
import struct
import sys
import time

# ---- GATT characteristics ----
HR_MEAS = "00002a37-0000-1000-8000-00805f9b34fb"
BATTERY = "00002a19-0000-1000-8000-00805f9b34fb"
PMD_CP = "fb005c81-02e7-f387-1cad-8acd2d8df0c8"  # Polar measurement data: control point
PMD_DATA = "fb005c82-02e7-f387-1cad-8acd2d8df0c8"  # Polar measurement data: data

# ---- PMD measurement types and start commands ----
ECG, ACC = 0x00, 0x02
ECG_FS, ACC_FS = 130, 200
# op 0x02 = start; settings: (0x00 sample rate, 1 value, u16) (0x01 resolution) (0x02 range)
START = {
    ECG: bytes([0x02, ECG, 0x00, 0x01, 0x82, 0x00, 0x01, 0x01, 0x0E, 0x00]),  # 130 Hz, 14 bit
    # 200 Hz, 16 bit, 8 g
    ACC: bytes([0x02, ACC, 0x00, 0x01, 0xC8, 0x00, 0x01, 0x01, 0x10, 0x00, 0x02, 0x01, 0x08, 0x00]),
}
STREAM_NAME = {ECG: "ECG", ACC: "ACC"}
CP_ERRORS = {  # PMD control point error codes (byte 3 of the 0xF0 response)
    1: "invalid op code",
    2: "invalid measurement type",
    3: "not supported",
    4: "invalid length",
    5: "invalid parameter",
    6: "already in state (stream already running?)",
    7: "invalid resolution",
    8: "invalid sample rate",
    9: "invalid range",
    10: "invalid MTU",
    11: "invalid number of channels",
    12: "invalid state",
    13: "device in charger",
}


# ---------------------------------------------------------------- decoding (no BLE needed, testable on its own)


def _signed(v, bits):
    """Interpret v as a `bits`-wide two's complement value (bits = 0 returns v unchanged)."""
    return v - (1 << bits) if bits and v & (1 << (bits - 1)) else v


def decode_delta(p, channels, ref_bits):
    """Decode a Polar delta-compressed frame: one reference sample, then blocks of [delta bits, count, packed deltas].

    Args:
        p: frame payload (after the 10-byte PMD header).
        channels: number of channels per sample.
        ref_bits: width of each channel of the reference sample, in bits.

    Returns:
        List of samples, each a list of `channels` ints (the reference sample first).
    """
    nb = ref_bits // 8
    out = [[int.from_bytes(p[c * nb : (c + 1) * nb], "little", signed=True) for c in range(channels)]]
    pos = channels * nb
    while pos + 2 <= len(p):
        bits, count = p[pos], p[pos + 1]
        pos += 2
        nbytes = (bits * channels * count + 7) // 8
        packed = int.from_bytes(p[pos : pos + nbytes], "little")
        pos += nbytes
        mask, k = (1 << bits) - 1, 0
        for _ in range(count):
            s = []
            for c in range(channels):
                s.append(out[-1][c] + _signed((packed >> k) & mask, bits))
                k += bits
            out.append(s)
    return out


def parse_pmd(d):
    """Decode one PMD data notification (raw or delta-compressed frame).

    Returns:
        (measurement type, sensor timestamp of the LAST sample [ns], samples). ECG: [uV, ...]; ACC: [[x,y,z] mg, ...].
        Other measurement types return an empty sample list.
    """
    mtype, ts, ftype, p = d[0], int.from_bytes(d[1:9], "little"), d[9], bytes(d[10:])
    if mtype == ECG:
        if ftype & 0x80:
            return mtype, ts, [s[0] for s in decode_delta(p, 1, 24)]
        return mtype, ts, [int.from_bytes(p[i : i + 3], "little", signed=True) for i in range(0, len(p) - 2, 3)]
    if mtype == ACC:
        if ftype & 0x80:
            return mtype, ts, decode_delta(p, 3, 16)
        w = {0x00: 1, 0x01: 2, 0x02: 3}[ftype]  # bytes per axis
        return (
            mtype,
            ts,
            [
                [int.from_bytes(p[i + a * w : i + (a + 1) * w], "little", signed=True) for a in range(3)]
                for i in range(0, len(p) - 3 * w + 1, 3 * w)
            ],
        )
    return mtype, ts, []


def parse_hr(d):
    """Decode a Heart Rate Measurement (0x2A37) notification into (bpm, [RR ms, ...]).

    RR values are converted from 1/1024 s units to ms.
    """
    flags = d[0]
    if flags & 0x01:
        hr, i = struct.unpack_from("<H", d, 1)[0], 3
    else:
        hr, i = d[1], 2
    if flags & 0x08:
        i += 2  # energy expended
    rr = []
    if flags & 0x10:
        while i + 1 < len(d):
            rr.append(struct.unpack_from("<H", d, i)[0] * 1000.0 / 1024.0)
            i += 2
    return hr, rr


class StreamFile:
    """Writes one stream; spreads the samples of a frame evenly back from the frame's last-sample timestamp.

    Attributes:
        path: output file path.
        fs: nominal sample rate in Hz.
        f: the open text file.
        last_ts: sensor timestamp [ns] of the previous frame's last sample.
        n: number of samples written.
    """

    def __init__(self, path, header, fs):
        self.path, self.fs = path, fs
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.f.write(header + "\n")
        self.last_ts, self.n = None, 0

    def write(self, phone, ts_last, samples):
        """Write one frame's samples, one line each, with sensor timestamps ending at ts_last.

        The sample spacing is the time since the previous frame divided by the sample count when that is below
        1.2x the nominal 1/fs; otherwise (or without a previous frame less than 2 s earlier) it is the nominal 1/fs.

        Args:
            phone: PC timestamp string for every line of the frame.
            ts_last: sensor timestamp [ns] of the last sample.
            samples: list of values or of [x, y, z] lists.
        """
        n = len(samples)
        if not n:
            return
        step = 1e9 / self.fs
        if self.last_ts is not None and 0 < ts_last - self.last_ts < 2_000_000_000:
            measured = (ts_last - self.last_ts) / n
            # A lost BLE packet before this one makes "measured" several times too long (2026-12-16: 36 ACC samples
            # stretched to 24.8 ms each); then keep the nominal spacing so the gap shows before this packet
            if measured < 1.2 * step:
                step = measured
        for i, s in enumerate(samples):
            vals = s if isinstance(s, list) else [s]
            self.f.write(f"{phone};{round(ts_last - (n - 1 - i) * step)};" + ";".join(map(str, vals)) + "\n")
        self.last_ts, self.n = ts_last, self.n + n

    def close(self):
        """Close the file."""
        self.f.close()


def now_str():
    """Return the PC's local time in ISO format with milliseconds (the "Phone timestamp" column)."""
    return dt.datetime.now().isoformat(timespec="milliseconds")


# ---------------------------------------------------------------- BLE


async def scan(seconds):
    """Scan for BLE devices for `seconds` and print address, RSSI and name, strongest signal first."""
    from bleak import BleakScanner

    print(f"scanning {seconds:.0f} s ...")
    found = await BleakScanner.discover(timeout=seconds, return_adv=True)
    for d, ad in sorted(found.values(), key=lambda x: -x[1].rssi):
        print(f"  {d.address}  {ad.rssi:4d} dBm  {d.name or ad.local_name or ''}")


async def find(name_part, seconds):
    """Scan up to `seconds` for the first device whose name contains name_part (case-insensitive).

    Raises:
        SystemExit: if no such device is found.
    """
    from bleak import BleakScanner

    print(f"scanning up to {seconds:.0f} s for a device named '*{name_part}*' ...")
    dev = await BleakScanner.find_device_by_filter(
        lambda d, ad: name_part.lower() in (d.name or ad.local_name or "").lower(), timeout=seconds
    )
    if dev is None:
        raise SystemExit(
            "no Polar H10 found. Wet the electrodes and wear the strap, close the Polar apps on the "
            "phone (or switch its Bluetooth off), check the PC's Bluetooth is on, then retry."
        )
    print(f"found {dev.name} [{dev.address}]")
    return dev


async def forget_pairing(address):
    """Windows only: remove the stored pairing with the H10. Returns True if there was one."""
    if sys.platform != "win32":
        return False
    from winrt.windows.devices.bluetooth import BluetoothLEDevice

    dev = await BluetoothLEDevice.from_bluetooth_address_async(int(address.replace(":", ""), 16))
    if dev is None or not dev.device_information.pairing.is_paired:
        return False
    await dev.device_information.pairing.unpair_async()
    dev.close()
    return True


@contextlib.asynccontextmanager
async def h10_connection(target, pmd, on_disconnect, scan_time):
    """Async context manager: connect to the H10 (on a freshly paired link when pmd=True), disconnect on exit.

    ECG/ACC need an encrypted (paired) link: "Insufficient Authentication" otherwise. On Windows the pairing must be
    made before the GATT connection (pairing an open connection fails). And, tested 2026-12-10 (H10 1D605F39,
    Windows 11, bleak 3.1): on a link that reconnects with a STORED pairing the H10 acknowledges the stream start but
    never sends a frame, while a freshly paired link streams every time. So the old pairing is removed and a new
    one made on every run (no prompt: Just Works pairing).

    Args:
        target: BLE address string or bleak device.
        pmd: True when ECG/ACC will be streamed (remove the stored pairing first, connect with pair=True).
        on_disconnect: bleak disconnected_callback.
        scan_time: seconds to look for the device again after removing the pairing.

    Yields:
        The connected BleakClient (3 connection attempts, 5 s apart).
    """
    from bleak import BleakClient, BleakScanner

    if pmd:
        addr = target if isinstance(target, str) else target.address
        if await forget_pairing(addr):
            print("removed the stored Windows pairing (the H10 streams ECG/ACC only on a fresh pairing)")
            await asyncio.sleep(5)
            target = await BleakScanner.find_device_by_address(addr, timeout=scan_time) or addr
    print("connecting" + (" and pairing" if pmd else "") + " ...")
    for attempt in range(3):
        cl = BleakClient(target, timeout=30, pair=pmd, disconnected_callback=on_disconnect)
        try:
            await cl.connect()
            break
        except Exception as e:
            if attempt == 2:
                raise
            print(f"  attempt {attempt + 1} failed ({e}); retrying in 5 s")
            await asyncio.sleep(5)
    try:
        yield cl
    finally:
        await cl.disconnect()


async def run(a):
    """Connect, start the requested streams and log them to files.

    Stops after a.time seconds, when a STOP file appears in the output folder, on Ctrl+C, or when the link has been
    down for more than 5 s. The files are flushed every second and closed on exit.

    Args:
        a: parsed command-line arguments.
    """
    target = a.address or await find(a.name, a.scan_time)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    out = a.out or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "captures", f"h10_{stamp}")
    os.makedirs(out, exist_ok=True)

    want = ([ECG] if a.ecg else []) + ([ACC] if a.acc else [])
    files = {}
    hr_file = StreamFile(os.path.join(out, f"H10_{stamp}_HR.txt"), "Phone timestamp;HR [bpm];RR-interval [ms]", 1)
    if ECG in want:
        files[ECG] = StreamFile(
            os.path.join(out, f"H10_{stamp}_ECG.txt"), "Phone timestamp;sensor timestamp [ns];ecg [uV]", ECG_FS
        )
    if ACC in want:
        files[ACC] = StreamFile(
            os.path.join(out, f"H10_{stamp}_ACC.txt"),
            "Phone timestamp;sensor timestamp [ns];X [mg];Y [mg];Z [mg]",
            ACC_FS,
        )
    state = {"hr": None, "rr": 0}
    lost = {"t": None}  # time the link was last seen down (Windows reports a short drop right after pairing)

    def on_hr(_, d):
        """HR notification: update the status and write one line per RR interval (one line without RR if none)."""
        hr, rr = parse_hr(bytes(d))
        state["hr"], state["rr"] = hr, state["rr"] + len(rr)
        ph = now_str()
        for r in rr or [None]:
            hr_file.f.write(f"{ph};{hr};{'' if r is None else f'{r:.1f}'}\n")

    def on_pmd(_, d):
        """PMD data notification: decode the frame and append it to its stream file."""
        mtype, ts, samples = parse_pmd(bytes(d))
        if mtype in files:
            files[mtype].write(now_str(), ts, samples)

    cp_resp = asyncio.Queue()
    try:
        async with h10_connection(
            target, bool(want), lambda _: lost.__setitem__("t", lost["t"] or time.monotonic()), a.scan_time
        ) as cl:
            started = []
            if want:
                # Leave the link alone for 2 s after connecting: Windows refreshes the services after the new pairing
                # and raises the MTU (23 -> 232, needed for the H10 frames). Touching the H10 earlier (tested: battery
                # read + HR subscribe right away) gave a stream that was acknowledged but never sent a frame.
                await asyncio.sleep(2)
                t_mtu = time.monotonic()
                while cl.mtu_size <= 23 and time.monotonic() - t_mtu < 5:
                    await asyncio.sleep(0.1)
                await cl.start_notify(PMD_CP, lambda _, d: cp_resp.put_nowait(bytes(d)))
                await cl.start_notify(PMD_DATA, on_pmd)
                for m in want:
                    await cl.write_gatt_char(PMD_CP, START[m], response=True)
                    r = await asyncio.wait_for(cp_resp.get(), 10)
                    if len(r) >= 4 and r[0] == 0xF0 and r[3] == 6:
                        # "already in state": a stream left running (earlier link / phone app). 2026-12-16 ACC was
                        # refused like this while ECG started; stop it and start again once.
                        print(f"  {STREAM_NAME[m]}: already running on the H10 - stopping it and starting again")
                        await cl.write_gatt_char(PMD_CP, bytes([0x03, m]), response=True)
                        with contextlib.suppress(asyncio.TimeoutError):  # no reply seen 2026-12-16; go on anyway
                            await asyncio.wait_for(cp_resp.get(), 3)
                        await asyncio.sleep(0.5)
                        await cl.write_gatt_char(PMD_CP, START[m], response=True)
                        r = await asyncio.wait_for(cp_resp.get(), 10)
                    if len(r) >= 4 and r[0] == 0xF0 and r[3] != 0:
                        print(f"  {STREAM_NAME[m]}: H10 refused the start ({CP_ERRORS.get(r[3], r[3])})")
                    else:
                        started.append(m)
                        print(f"  {STREAM_NAME[m]} streaming")
            await cl.start_notify(HR_MEAS, on_hr)
            try:
                print(f"battery {(await cl.read_gatt_char(BATTERY))[0]} %")
            except Exception:
                pass
            print(f"logging to {out}  (Ctrl+C to stop)")

            t0 = time.monotonic()
            try:
                stop_file = os.path.join(out, "STOP")
                while a.time is None or time.monotonic() - t0 < a.time:
                    await asyncio.sleep(1)
                    for f in [hr_file, *files.values()]:  # on disk every second: a killed run keeps its data
                        f.f.flush()
                    if os.path.exists(stop_file):  # clean stop without Ctrl+C (background runs)
                        os.remove(stop_file)
                        print("\nSTOP file found - stopping")
                        break
                    if cl.is_connected:
                        lost["t"] = None
                    elif lost["t"] is None:
                        lost["t"] = time.monotonic()
                    elif time.monotonic() - lost["t"] > 5:
                        break
                    parts = [
                        f"{time.monotonic() - t0:6.0f} s",
                        ("HR - (no skin contact?)" if state["hr"] == 0 else f"HR {state['hr'] or '-':>3} bpm"),
                        f"RR {state['rr']}",
                    ]
                    parts += [f"{STREAM_NAME[m]} {files[m].n}" for m in files]
                    print("\r  " + " | ".join(parts) + "   ", end="", flush=True)
                    if started and 5 <= time.monotonic() - t0 < 6 and not any(files[m].n for m in started):
                        print(
                            "\n  WARNING: no ECG/ACC data although the H10 accepted the start. Stop (Ctrl+C) and "
                            "run again; if it repeats, unpair the H10 in Windows Settings > Bluetooth."
                        )
            finally:
                print()
                if not cl.is_connected:
                    print("H10 disconnected (out of range, strap taken off, or battery low); files are kept.")
                else:
                    for m in started:
                        try:
                            await cl.write_gatt_char(PMD_CP, bytes([0x03, m]), response=True)
                        except Exception:
                            pass
    finally:
        hr_file.close()
        for f in files.values():
            f.close()
        print("saved:")
        for f in [hr_file, *files.values()]:
            print(f"  {f.path}  ({f.n if f is not hr_file else state['rr']} {'samples' if f is not hr_file else 'RR'})")


def main():
    """Parse the command line and run the BLE scan or the logger."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scan", action="store_true", help="only list BLE devices nearby")
    ap.add_argument(
        "--name", default="Polar H10", help="part of the device name, e.g. the strap ID (default 'Polar H10')"
    )
    ap.add_argument("--address", help="connect to this BLE address directly (skips the scan)")
    ap.add_argument("--scan-time", type=float, default=15, help="seconds to look for the strap (default 15)")
    ap.add_argument("-t", "--time", type=float, help="stop after this many seconds (default: until Ctrl+C)")
    ap.add_argument("--out", help="output folder (default captures/h10_<time>)")
    ap.add_argument("--no-ecg", dest="ecg", action="store_false", help="do not stream ECG")
    ap.add_argument("--no-acc", dest="acc", action="store_false", help="do not stream the accelerometer")
    a = ap.parse_args()
    try:
        import bleak  # noqa: F401
    except ImportError:
        raise SystemExit("needs the bleak package:  python -m pip install bleak")
    try:
        asyncio.run(scan(a.scan_time) if a.scan else run(a))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main())
