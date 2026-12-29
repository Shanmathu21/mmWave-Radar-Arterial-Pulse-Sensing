"""BGT60TR13C register-list generator from GUI-style parameters (config.json "fmcw_single_shape").

Method recovered by decoding Infineon's generated register lists ("XENSIV BGT60TRXX register configurator,
SDK v3.3.0", Infineon/mtb-example-psoc6-radar-presence source/radar_*_config.h + .json; read for reference only,
not redistributed) against the BGT60TR13C datasheet v2.4.9 formulas:

  * 1 chirp per shape group (PLL1_7.REPS=0), FRAME_LEN = chirps-1, CCR0.REPT=15, endless frames (CCR2 MAX=0)
  * between chirps: interchirp (PLL1_7.PD_MODE=0, CONT=1) for T_SED = T_chirp - (T_START+T_RAMP+T_END+T_EDU)
  * after a frame: deep-sleep-continuous (CCR1.PD_MODE=2, CCR0.CONT_MODE=1) for T_FED
  * T_frame = T_WU + T_INIT0 + T_INIT1 + (N-1)*T_chirp + (T_START+T_RAMP+T_END+T_EDU) + T_FED
  * start frequency = RF frequency when the PA switches on (T_PAEN after ramp_start),
    end frequency   = frequency at the end of ADC sampling (T_SSTART + T_ACQ after PA on)
    -> slope = (f_end - f_start) / (T_SSTART + T_ACQ); ramp starts (T_PAEN - T_START) earlier (PA still off)
  * RTU = ceil((T_PAEN + T_SSTART + T_ACQ - T_START) / 100 ns)       (DS §3.4.1 with T_ECM > 0)
Datasheet formulas: §3.4.2 (FSU/RSU), Tables 21/33/34/36/37/38 (timers), §4.10/4.11 (channel sets).

C twin in the firmware: firmware_v2/src/bgt60_cfg.c - keep both in sync.

Run as a script to validate against Infineon-generated lists:
  python bgt60_config.py <config.json> <radar_config.h> [<json> <h> ...]
"""

import math

F_CLK = 80e6
T_CLK = 1 / F_CLK

# ---- Fixed values used by the Infineon configurator (decoded; identical in both reference lists) ----
TR_WKUP_MUL, TR_WKUP = 8, 39  # T_WU = 998.5 us (bandgap wake, DS Table 61: 300..1000 us)
TR_INIT0_MUL, TR_INIT0 = 1, 225  # T_INIT0 = 45.05 us
TR_INIT1_MUL, TR_INIT1 = 0, 70  # T_INIT1 = 7.04 us
TR_START, TR_END, TR_EDU = 10, 14, 0  # T_START 1.125 us, T_END 1.4625 us, T_EDU 2 clk
TR_PAEN, TR_SSTART = 30, 31  # T_PAEN 3.0 us, T_SSTART 3.1125 us
BB_RSTCNT = 127
T_FASTDOWN_BUDGET = 40 * T_CLK  # 0.5 us
PACR1, PACR2 = 0xE967FD, 0x0805B4
CSCI, CSCDS, CSC_UNUSED = 0x000BE0, 0x000B60, 0x000480
SADC_CTRL = 0x010700  # TC_TRIM 4, OVERS_CFG 3 (x32, 10 bit), SD_EN
SFCTL_RSVD = 0x1E << 19  # RSVD 23:19 as written by the configurator
SFCTL_FIFO_LP = 1 << 13
# fmt: off
REG_ADDRS = [0x00, 0x01, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12,
             0x16, 0x1D, 0x24, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
             0x3F, 0x47, 0x4F, 0x56, 0x5B]  # addresses emitted by to_words(), in this order
# fmt: on


def t_mul(tr, mul):
    """Duration in seconds of a TR/MUL timer: (TR * 2^MUL * 8 + MUL + 3) clock cycles.

    Formula shared by T_WU, T_INIT0, T_INIT1, T_SED and T_FED.
    """
    return (tr * (1 << mul) * 8 + mul + 3) * T_CLK


def best_mul_timer(t, max_mul=10):
    """Find the closest (mul, tr) for the (TR*2^MUL*8 + MUL + 3) timers; MUL <= 10 (DS: only <=10 verified).

    Args:
        t: wanted duration in seconds.
        max_mul: largest MUL value to try.

    Returns:
        (mul, tr) with 1 <= tr <= 255 whose duration is closest to t.

    Raises:
        ValueError: if no (mul, tr) pair is in range.
    """
    best = None
    for mul in range(0, max_mul + 1):
        tr = round((t / T_CLK - mul - 3) / (8 * (1 << mul)))
        if 1 <= tr <= 255:
            err = abs(t_mul(tr, mul) - t)
            if best is None or err < best[0] - 1e-12:
                best = (err, mul, tr)
    if best is None:
        raise ValueError(f"timer {t} s not representable")
    return best[1], best[2]


def timings():
    """Return the fixed timer durations in seconds (T_WU, T_INIT0, T_INIT1, T_START, T_END, T_EDU, T_PAEN, T_SSTART)."""
    return dict(
        T_WU=t_mul(TR_WKUP, TR_WKUP_MUL),
        T_INIT0=t_mul(TR_INIT0, TR_INIT0_MUL),
        T_INIT1=t_mul(TR_INIT1, TR_INIT1_MUL),
        T_START=(TR_START * 8 + 10) * T_CLK,
        T_END=(TR_END * 8 + 5) * T_CLK,
        T_EDU=(2 if TR_EDU == 0 else 8 * TR_EDU + 5) * T_CLK,
        T_PAEN=TR_PAEN * 8 * T_CLK,
        T_SSTART=(TR_SSTART * 8 + 1) * T_CLK,
    )


def generate(cfg, fifo_cref=None, miso_hs=False):
    """Generate the BGT60TR13C register values for a GUI-style configuration.

    Args:
        cfg: dict with GUI fields (start_frequency_Hz/end_frequency_Hz or lower/upper_frequency_Hz,
            sample_rate_Hz, num_samples_per_chirp, num_chirps_per_frame, chirp_repetition_time_s,
            frame_repetition_time_s, rx_antennas, tx_antennas, tx_power_level, if_gain_dB, hp_cutoff_Hz).
            rx_antennas is a list of 1-based RX numbers. Defaults when absent: if_gain_dB 33,
            hp_cutoff_Hz 80000, tx_power_level 31, tx_antennas [1].
        fifo_cref: FIFO CREF value for SFCTL (0x06) bits 12:0; default min(words per frame, 8192) - 1.
        miso_hs: if True, also set SFCTL bit 16.

    Returns:
        (regs, achieved): regs maps register address -> 24-bit value; achieved holds the values actually
        realised after quantisation (sample rate, start/end frequency, chirp and frame repetition time,
        IF gain, words_per_frame, ramp time, slope).

    Raises:
        ValueError: if the sample rate, IF gain or a timer cannot be represented.
        KeyError: if hp_cutoff_Hz is not 20000, 45000, 70000 or 80000.
    """
    # The Infineon configurator works on a 100 kHz frequency grid
    # (decoded: lower 61020098000 -> header START 61020100000)
    f0 = round(cfg.get("start_frequency_Hz", cfg.get("lower_frequency_Hz")) / 1e5) * 1e5
    f1 = round(cfg.get("end_frequency_Hz", cfg.get("upper_frequency_Hz")) / 1e5) * 1e5
    n_s, n_c = cfg["num_samples_per_chirp"], cfg["num_chirps_per_frame"]
    rx = cfg["rx_antennas"]
    tm = timings()

    adc_div = round(F_CLK / cfg["sample_rate_Hz"])
    if not 20 <= adc_div <= 1023:
        raise ValueError("sample rate out of range (ADC_DIV 20..1023)")
    fs = F_CLK / adc_div
    t_acq = n_s / fs
    slope = (f1 - f0) / (tm["T_SSTART"] + t_acq)  # Hz/s
    rsu = round(slope * T_CLK * 2**20 / 640e6)
    slope_q = rsu * 640e6 / 2**20 / T_CLK
    f_ramp0 = f0 - slope_q * (tm["T_PAEN"] - tm["T_START"])
    fsu = round((f_ramp0 / 640e6 - 96) * 2**20)
    rtu = math.ceil(round((tm["T_PAEN"] + tm["T_SSTART"] + t_acq - tm["T_START"]) / (8 * T_CLK), 6))
    t_ramp = rtu * 8 * T_CLK
    active = tm["T_START"] + t_ramp + tm["T_END"] + tm["T_EDU"]
    # The configurator budgets 0.5 us more per chirp when picking T_SED (decoded; = DS 500 ns fast-down default)
    sed_mul, sed = best_mul_timer(cfg["chirp_repetition_time_s"] - active - T_FASTDOWN_BUDGET)
    t_chirp = active + t_mul(sed, sed_mul)
    fixed = tm["T_WU"] + tm["T_INIT0"] + tm["T_INIT1"] + (n_c - 1) * t_chirp + active
    fed_mul, fed = best_mul_timer(cfg["frame_repetition_time_s"] - fixed, max_mul=15)  # Infineon uses MUL 12
    t_frame = fixed + t_mul(fed, fed_mul)

    # Gains: first stage 18 dB (HP_GAIN=1) or 30 dB (0), then VGA in 5 dB steps 0..30 (DS Table 30/57)
    g = cfg.get("if_gain_dB", 33)
    hp_gain = 1 if g < 30 else 0
    vga = round((g - (18 if hp_gain else 30)) / 5)
    if not 0 <= vga <= 6:
        raise ValueError("if_gain_dB must be 18..60")
    hpf_sel = {20000: 0, 45000: 1, 70000: 2, 80000: 3}[cfg.get("hp_cutoff_Hz", 80000)]

    rx_bits = 0
    bbch = 0
    for r in rx:  # RXn mixer + LO buffer, baseband channel n
        rx_bits |= 3 << (12 + 2 * (r - 1))
        bbch |= 1 << (r - 1)
    tx_on = 1 if cfg.get("tx_antennas", [1]) else 0
    csu0 = (1 << 20) | rx_bits | (1 << 11) | (1 << 10) | (1 << 6) | (1 << 4) | tx_on
    csu1 = (bbch << 20) | (BB_RSTCNT << 13) | (1 << 12) | (1 << 10) | (cfg.get("tx_power_level", 31) & 31)
    csu2 = 0
    for ch in (1, 2, 3):  # the configurator writes gain/HPF for all 3 channels, even unused ones
        csu2 |= (hp_gain << (20 + ch - 1)) | (vga << (2 + 5 * (ch - 1))) | (hpf_sel << (5 * (ch - 1)))

    words_per_frame = n_s * n_c * len(rx) // 2
    if fifo_cref is None:
        fifo_cref = min(words_per_frame, 8192) - 1
    regs = {
        0x00: (TR_WKUP_MUL << 12) | (TR_WKUP << 4) | (3 << 19) | (3 << 17),
        0x01: (adc_div << 14) | (1 << 9) | (4 << 2),
        0x04: PACR1,
        0x05: PACR2,
        0x06: SFCTL_RSVD | SFCTL_FIFO_LP | ((1 << 16) if miso_hs else 0) | (fifo_cref & 0x1FFF),
        0x07: SADC_CTRL,
        0x08: 0,
        0x09: 0,
        0x0A: 0,
        0x0B: CSCI,
        0x0C: 0,
        0x0D: 0,
        0x0E: 0,
        0x0F: CSCDS,
        0x10: csu0,
        0x11: csu1,
        0x12: csu2,
        0x16: 0x000490,
        0x1D: CSC_UNUSED,
        0x24: CSC_UNUSED,
        0x2B: CSC_UNUSED,
        0x2C: (TR_INIT1_MUL << 22) | (TR_INIT1 << 14) | (15 << 10) | (1 << 9) | TR_END,
        0x2D: (fed_mul << 19) | (fed << 11) | (2 << 9) | TR_START,
        0x2E: ((n_c - 1) << 12) | 0,
        0x2F: (TR_INIT0_MUL << 22) | (TR_INIT0 << 14) | (TR_SSTART << 9) | TR_PAEN,
        0x30: fsu & 0xFFFFFF,
        0x31: rsu & 0xFFFFFF,
        0x32: (TR_EDU << 16) | rtu,
        0x33: n_s,
        0x34: 0,
        0x35: 0,
        0x36: 0,
        0x37: (sed_mul << 19) | (sed << 11) | (0 << 9) | (1 << 8) | (1 << 4) | 0,
        0x3F: 1 << 8,
        0x47: 1 << 8,
        0x4F: 1 << 8,
        0x56: 0,
        0x5B: 0,
    }
    f_pa_on = 640e6 * (96 + fsu / 2**20) + slope_q * (tm["T_PAEN"] - tm["T_START"])
    achieved = dict(
        sample_rate_Hz=fs,
        start_frequency_Hz=f_pa_on,
        end_frequency_Hz=f_pa_on + slope_q * (tm["T_SSTART"] + t_acq),
        chirp_repetition_time_s=t_chirp,
        frame_repetition_time_s=t_frame,
        if_gain_dB=(18 if hp_gain else 30) + 5 * vga,
        words_per_frame=words_per_frame,
        ramp_time_s=t_ramp,
        slope_Hz_per_s=slope_q,
    )
    return regs, achieved


def to_words(regs):
    """Return the SPI write words for REG_ADDRS in order.

    Each word is ADDR[31:25] | 1<<24 | DATA (same form as Infineon register_list[]).
    """
    return [(a << 25) | (1 << 24) | (regs[a] & 0xFFFFFF) for a in REG_ADDRS]


# Reference GUI configuration (fmcw_single_shape fields); capture_lib falls back to it.
REFERENCE_GUI = dict(
    start_frequency_Hz=58e9,
    end_frequency_Hz=63.5e9,
    num_samples_per_chirp=256,
    num_chirps_per_frame=8,
    rx_antennas=[1, 2, 3],
    tx_antennas=[1],
    tx_power_level=10,
    if_gain_dB=18,
    hp_cutoff_Hz=20000,
    aaf_cutoff_Hz=500000,
    sample_rate_Hz=2e6,
    chirp_repetition_time_s=0.001,
    frame_repetition_time_s=1 / 30,
    mimo_mode="off",
)


if __name__ == "__main__":
    import json
    import re
    import sys

    # Validation against Infineon-generated lists (paths given on the command line as <json> <h> pairs)
    for jpath, hpath in zip(sys.argv[1::2], sys.argv[2::2]):
        j = json.load(open(jpath))["device_config"]["fmcw_single_shape"]
        j.setdefault("hp_cutoff_Hz", 80000)
        ref = [int(v, 16) for v in re.findall(r"0x([0-9a-fA-F]+)UL", open(hpath).read())]
        hdr = open(hpath).read()
        cref = ref[4] & 0x1FFF
        regs, ach = generate(j, fifo_cref=cref)
        mine = to_words(regs)
        print(f"== {hpath.split('/')[-1]}")
        diff = [(i, r, m) for i, (r, m) in enumerate(zip(ref, mine)) if r != m]
        for i, r, m in diff:
            print(f"   reg 0x{r >> 25:02X}: infineon 0x{r & 0xFFFFFF:06X}  mine 0x{m & 0xFFFFFF:06X}")
        print(f"   {len(ref) - len(diff)}/{len(ref)} registers identical")
        for k in ("START_FREQ_HZ", "END_FREQ_HZ", "SAMPLE_RATE", "CHIRP_REPETITION_TIME_S", "FRAME_REPETITION_TIME_S"):
            m = re.search(k + r"\s+\(([0-9.e+-]+)\)", hdr)
            print(
                f"   {k:28s} infineon {m.group(1) if m else '-':>14s}   mine {ach[{'START_FREQ_HZ':'start_frequency_Hz','END_FREQ_HZ':'end_frequency_Hz','SAMPLE_RATE':'sample_rate_Hz','CHIRP_REPETITION_TIME_S':'chirp_repetition_time_s','FRAME_REPETITION_TIME_S':'frame_repetition_time_s'}[k]]:.7g}"
            )
