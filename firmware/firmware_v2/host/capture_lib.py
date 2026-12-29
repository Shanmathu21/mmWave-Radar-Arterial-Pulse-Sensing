"""Build a capture folder from a list of decoded packets (live USB stream or flash dump - same packets).

  <out>/<name><YYYYMMDD-HHMMSS>/
    meta.json, RadarIfxAvian_00/{config.json, format.version, meta.json, radar.npy}   Infineon Radar Fusion GUI layout
    radar_timestamps_us.npy
    Max86174_00/{ppg.npy (N,2) int32 [PD1, PD2], ppg_tags.npy (N, samples/frame), ppg_timestamps_us.npy, ppg.csv,
                 ppg_status.npy (one row per FIFO service, see config.json), config.json,
                 ppg_ambient.npy (N,2) only with the ambient slot (firmware_v2 2.2.0 amb=1)}
    Bmi270_00/{imu.npy (N,6) int16 raw [ax,ay,az,gx,gy,gz], imu_timestamps_us.npy, imu_sensortime.npy,
               imu_temp_raw.npy, imu.csv (scaled), config.json}
    fyp_capture_info.json   integrity counters for every stream + firmware logs
All *_timestamps_us.npy are the MCU TIM2 1 MHz clock (unwrapped) -> streams align directly.
Rule: data of a stream counts only after the LAST "<RADAR|PPG|IMU> started" log before it (stale data dropped).
"""

import json
import os
import platform
import re
import subprocess

import numpy as np

import bgt60_config as bc
import fyp_proto as fp

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ACC_RANGE_G = [2, 4, 8, 16]  # BMI270 ACC_RANGE code -> +-g (bmi2_defs.h)
GYR_RANGE_DPS = [2000, 1000, 500, 250, 125]  # GYR_RANGE code -> +-deg/s
IMU_ODR_HZ = {6: 25, 7: 50, 8: 100, 9: 200, 10: 400}


def _kv(line):
    """Return every key=<integer> pair in a log line as a dict of ints."""
    return {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", line)}


def radar_cfg_from_log(logs):
    """Return the radar settings from the last "CFG radar ..." log line (app_config.h values as compiled).

    The line is logged by firmware v1 and firmware_v2. Without such a line, a copy of bc.REFERENCE_GUI is returned.

    Returns:
        GUI-style config dict (fmcw_single_shape fields) for bgt60_config.generate().
    """
    lines = [l for l in logs if l.startswith("CFG radar")]
    if not lines:
        return dict(bc.REFERENCE_GUI)
    k = _kv(lines[-1])
    return dict(
        start_frequency_Hz=k["start_khz"] * 1e3,
        end_frequency_Hz=k["end_khz"] * 1e3,
        num_samples_per_chirp=k["samples"],
        num_chirps_per_frame=k["chirps"],
        rx_antennas=[i + 1 for i in range(3) if k["rx_mask"] >> i & 1],
        tx_antennas=[i + 1 for i in range(1) if k["tx_mask"] >> i & 1],
        tx_power_level=k["tx_power"],
        if_gain_dB=k["if_gain_db"],
        hp_cutoff_Hz=k["hp_hz"],
        aaf_cutoff_Hz=k["aaf_hz"],
        sample_rate_Hz=float(k["fs_hz"]),
        chirp_repetition_time_s=k["chirp_ns"] * 1e-9,
        frame_repetition_time_s=k["frame_ns"] * 1e-9,
        mimo_mode="off",
    )


# Columns of Max86174_00/ppg_status.npy (one row per PPG packet = FIFO service).
PPG_STATUS_COLS = [
    "t_us",
    "frame_idx",
    "n_samples",
    "status1",
    "status2",
    "fifo_count",
    "ovf",
    "flags",
    "read_latency_us",
]


def ppg_settings(logs):
    """Return the PPG settings of the last "PPG started" log line.

    firmware_v2 >= 2.2.0 logs every field in "PPG config fr_div=..." just before it; older firmware only logs
    fr_div / LED1 / ADC_RGE / TINT in the started line (rest = power-on use).

    Returns:
        (start, kv, cfg): the "PPG started" line, the numbers parsed from it, and the full register-code dict
        (PPG_CFG_DEFAULTS field names).
    """
    start = [l for l in logs if l.startswith("PPG started")][-1]
    kv = {
        k: int(v) for k, v in re.findall(r"(fr_div|LED1|ADC_RGE|TINT|spf|i2c_khz|readback-mismatch)[= ]+(\d+)", start)
    }
    cfg = None
    k_start = max(i for i, l in enumerate(logs) if l.startswith("PPG started"))
    for l in reversed(logs[:k_start]):
        if l.startswith("PPG config fr_div="):
            cfg = {fp.PPG_CFG_ALIASES.get(k, k): v for k, v in _kv(l).items()}
            break
        if l.startswith("PPG started"):
            break
    if cfg is None:  # firmware before 2.2.0: the fixed bring-up register image
        a = kv.get("ADC_RGE", 3)
        cfg = dict(
            fp.PPG_CFG_DEFAULTS,
            fr_clk_div=kv.get("fr_div", 512),
            led_pa=kv.get("LED1", 0),
            adc_rge1=a,
            adc_rge2=a,
            tint=kv.get("TINT", 3),
            n_exp=0,
            led_rge=0,
            dac1=0,
            dac2=0,
            alc_dis=0,
            fdm=0,
            led_settle=1,
            pd_settle=1,
            filt=0,
            sinc3=0,
            amb=0,
        )
    return start, kv, cfg


def ppg_build(ppg, logs, cap):
    """Write Max86174_00/ (npy files, ppg.csv, config.json) into the capture folder.

    Args:
        ppg: [(t_us, hdr, tags, values)] after the last "PPG started".
        logs: firmware log lines (for the PPG settings).
        cap: capture folder.

    Returns:
        The info["ppg"] dict (frame count, gap / overflow / error counters, frame layout, settings).
    """
    start, kv, cfg = ppg_settings(logs)
    spf = kv.get("spf", fp.ppg_samples_per_frame(cfg))
    fr_div = cfg["fr_clk_div"]
    t_frame = fr_div / 32768.0 * 1e6
    vals, tags, tsr = [], [], []
    for tint, h, tg, v in ppg:
        k = len(v) // spf
        for j in range(k):
            vals.append(v[spf * j : spf * j + spf])
            tags.append(tg[spf * j : spf * j + spf])
            tsr.append(tint + j * t_frame)  # INTB edge = oldest frame in the packet (INTB latched)
    V = np.array(vals, dtype=np.int32).reshape(-1, spf)
    T = np.array(tags, dtype=np.uint8).reshape(-1, spf)
    PT = np.round(np.array(tsr)).astype(np.int64)
    # Frame layout: the most common tag tuple made of measurement tags only (MEAS1: tag 0 = PD1, 6 = PD2,
    # DS p.29-30; 0xD ALC / 0xE exposure overflow and 0xF are not measurements), else the known MEAS1(+MEAS2) order.
    # Frames with any other tuple (overflow tags, misaligned reads) are kept in place and marked not valid.
    canon = [0, 6] + ([1, 7] if spf == 4 else [])
    if len(T):
        uniq, cnt = np.unique(T, axis=0, return_counts=True)
        ok = [
            i
            for i in range(len(uniq))
            if 0 in uniq[i] and 6 in uniq[i] and uniq[i].max() < 12 and len(set(uniq[i].tolist())) == spf
        ]
        if ok:
            canon = [int(x) for x in uniq[max(ok, key=lambda i: cnt[i])]]
    led_pos = [canon.index(0), canon.index(6)]
    amb_pos = sorted((p for p in range(spf) if p not in led_pos), key=lambda p: canon[p]) if spf > 2 else []
    P = V[:, led_pos]
    valid = np.all(T == np.array(canon, dtype=np.uint8), axis=1).astype(int) if len(T) else np.zeros(0, int)
    pdir = os.path.join(cap, "Max86174_00")
    os.makedirs(pdir, exist_ok=True)
    np.save(os.path.join(pdir, "ppg.npy"), P)
    np.save(os.path.join(pdir, "ppg_tags.npy"), T)
    np.save(os.path.join(pdir, "ppg_timestamps_us.npy"), PT)
    if amb_pos:
        np.save(os.path.join(pdir, "ppg_ambient.npy"), V[:, amb_pos])
    S = np.array(
        [
            (
                t,
                h["frame_idx"],
                h["n_samples"],
                h["status1"],
                h["status2"],
                h["fifo_count"],
                h["ovf"],
                h["flags"],
                h["read_latency_us"],
            )
            for t, h, _, _ in ppg
        ],
        dtype=np.int64,
    ).reshape(-1, len(PPG_STATUS_COLS))
    np.save(os.path.join(pdir, "ppg_status.npy"), S)
    adc1, adc2 = fp.PPG_ADC_UA[cfg["adc_rge1"]], fp.PPG_ADC_UA[cfg["adc_rge2"]]
    led_ma = cfg["led_pa"] * 0.125 if cfg["led_rge"] == 0 else None
    json.dump(
        {
            "device": "MAX86174A",
            "frame_rate_nominal_hz": 32768.0 / fr_div,
            "fr_clk_div": fr_div,
            "led": "LED1_DRV (green), driver A",
            "led_current_mA": led_ma,
            "led_current_note": "code x 0.125 mA at led_rge 0 (32 mA range); other led_rge: see the datasheet",
            "adc_full_scale_uA": adc1,
            "adc_full_scale_uA_pd2": adc2,
            "integration_time_us": fp.PPG_TINT_US[cfg["tint"]],
            "settings": cfg,
            "settings_note": "register codes (firmware ppg.h ppg_cfg_t)",
            "samples_per_frame": spf,
            "frame_tag_order": canon,
            "led_positions": led_pos,
            "ambient_positions": amb_pos,
            "i2c_khz": kv.get("i2c_khz", 100),
            "columns": ["PPG1 = PD1", "PPG2 = PD2"],
            "ambient_columns": ["PD1 ambient (MEAS2, LED off)", "PD2 ambient"] if amb_pos else [],
            "status_columns": PPG_STATUS_COLS,
            "status_bits": "status1 bit3 exposure overflow (EXP_OVF), status2 bit0 LED1_COMPB (LED headroom low); "
            "flags bit0 serviced on level, bit1 I2C error",
            "units": "ADC counts, 20-bit two's complement (positive full scale 524287)",
            "timestamps": "MCU TIM2 1 MHz (same clock as radar and IMU)",
            "firmware_log": start,
        },
        open(os.path.join(pdir, "config.json"), "w"),
        indent=4,
    )
    with open(os.path.join(pdir, "ppg.csv"), "w", newline="") as f:
        led_txt = f"{led_ma}" if led_ma is not None else f"code {cfg['led_pa']} (led_rge {cfg['led_rge']})"
        f.write(f"# MAX86174A PPG, LED {led_txt} mA, ADC FS {adc1} uA; counts -> uA: x {adc1}/524288\n")
        f.write("t_s,t_us,ppg1_pd1,ppg2_pd2,tag1,tag2,valid" + (",amb_pd1,amb_pd2" if amb_pos else "") + "\n")
        for i in range(len(PT)):
            f.write(
                f"{(PT[i] - PT[0]) / 1e6:.6f},{PT[i]},{P[i, 0]},{P[i, 1]},{T[i, led_pos[0]]},{T[i, led_pos[1]]},"
                f"{valid[i]}" + (f",{V[i, amb_pos[0]]},{V[i, amb_pos[1]]}" if amb_pos else "") + "\n"
            )
    fidx = [h["frame_idx"] for _, h, _, _ in ppg]
    return {
        "frames": int(P.shape[0]),
        "service_idx_gaps": int(np.sum(np.diff(fidx) - 1)) if len(fidx) > 1 else 0,
        "ovf_samples": int(sum(h["ovf"] for _, h, _, _ in ppg)),
        "i2c_errors": int(sum(1 for _, h, _, _ in ppg if h["flags"] & 2)),
        "led1_compb": int(sum(1 for _, h, _, _ in ppg if h["status2"] & 1)),
        "exp_ovf": int(sum(1 for _, h, _, _ in ppg if h["status1"] & 0x08)),
        "bad_tags": int(np.sum(valid == 0)),
        "samples_per_frame": spf,
        "frame_tag_order": canon,
        "config_readback_mismatch": kv.get("readback-mismatch"),
        "settings": cfg,
    }


def build(packets, out_dir, name, started, source="usb", extra_info=None, cap_dir=None):
    """Build a capture folder (layout in the module docstring) from decoded packets.

    Args:
        packets: iterable of (type, seq, t_us, payload) in arrival order. t_us may already be unwrapped (64-bit).
        out_dir: parent folder of the capture folder.
        name: capture folder name prefix.
        started: aware datetime of the capture start (folder name and meta.json).
        source: value of "source" in fyp_capture_info.json.
        extra_info: extra keys merged into fyp_capture_info.json.
        cap_dir: exact output folder (default <out_dir>/<name><date-time>).

    Returns:
        (cap, info): the capture folder path and the dict written to fyp_capture_info.json.
    """
    logs = []
    unwrap = {k: fp.Unwrap32() for k in (3, 4, 5)}
    radar, ppg, imu = [], [], []
    fw_words, last_seq, gaps = [], {}, {}
    # Split the packets per stream; a "<STREAM> started" log line discards that stream's earlier data.
    for typ, seq, ts, pl in packets:
        if typ in last_seq and seq != (last_seq[typ] + 1) & 0xFFFFFFFF:
            gaps[typ] = gaps.get(typ, 0) + ((seq - last_seq[typ] - 1) & 0xFFFFFFFF)
        last_seq[typ] = seq
        if typ == 2:
            line = pl.decode(errors="replace")
            logs.append(line)
            if line.startswith("RADAR started"):
                radar.clear()
            elif line.startswith("RADAR chip"):
                fw_words.clear()
            elif line.startswith("RADAR regs"):
                fw_words += [int(x, 16) for x in line.split()[2:]]
            elif line.startswith("PPG started"):
                ppg.clear()
            elif line.startswith("IMU started"):
                imu.clear()
        elif typ == 3:
            h, g, raw = fp.parse_radar(pl)
            radar.append((unwrap[3](ts), h, raw))
        elif typ == 4:
            h, tg, v = fp.parse_ppg(pl)
            ppg.append((unwrap[4](ts), h, tg, v))
        elif typ == 5:
            h, d = fp.parse_imu(pl)
            imu.append((unwrap[5](ts), h, d))

    # ---- capture folder, git revision, top-level meta.json ----
    cap = cap_dir or os.path.join(out_dir, f"{name}{started.strftime('%Y%m%d-%H%M%S')}")
    os.makedirs(cap, exist_ok=True)
    try:
        git = subprocess.run(
            ["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True
        ).stdout.strip()
    except OSError:
        git = "unknown"
    info = {
        "source": source,
        "git": git,
        "packet_seq_gaps": {fp.TYPES.get(k, k): v for k, v in gaps.items()},
        "firmware_logs": logs,
    }
    if extra_info:
        info.update(extra_info)
    json.dump(
        {
            "date_captured": started.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "hostname": "unknown",
            "ifxdaq_version": "1.0.0",
            "machine": platform.machine(),
            "os": platform.system(),
            "os_version": "",
            "username": "",
        },
        open(os.path.join(cap, "meta.json"), "w"),
        indent=4,
    )

    # ---- radar ----
    if radar:
        cfg = radar_cfg_from_log(logs)
        regs, ach = bc.generate(cfg, miso_hs=True)
        F = np.ascontiguousarray(
            np.stack(
                [
                    fp.deinterleave(raw, h["n_samples"], h["n_chirps"], bin(h["rx_mask"]).count("1"))
                    for _, h, raw in radar
                ]
            ).astype(np.uint16)
        )
        tus = np.array([t for t, _, _ in radar], dtype=np.int64)
        idx = [h["frame_idx"] for _, h, _ in radar]
        rdir = os.path.join(cap, "RadarIfxAvian_00")
        os.makedirs(rdir, exist_ok=True)
        json.dump(
            {
                "device_config": {
                    "fmcw_single_shape": {
                        "aaf_cutoff_Hz": cfg["aaf_cutoff_Hz"],
                        "chirp_repetition_time_s": ach["chirp_repetition_time_s"],
                        "end_frequency_Hz": int(round(ach["end_frequency_Hz"])),
                        "frame_repetition_time_s": ach["frame_repetition_time_s"],
                        "hp_cutoff_Hz": cfg["hp_cutoff_Hz"],
                        "if_gain_dB": ach["if_gain_dB"],
                        "mimo_mode": cfg["mimo_mode"],
                        "num_chirps_per_frame": cfg["num_chirps_per_frame"],
                        "num_samples_per_chirp": cfg["num_samples_per_chirp"],
                        "rx_antennas": cfg["rx_antennas"],
                        "sample_rate_Hz": int(round(ach["sample_rate_Hz"])),
                        "start_frequency_Hz": int(round(ach["start_frequency_Hz"])),
                        "tx_antennas": cfg["tx_antennas"],
                        "tx_power_level": cfg["tx_power_level"],
                    }
                }
            },
            open(os.path.join(rdir, "config.json"), "w"),
            indent=4,
        )
        open(os.path.join(rdir, "format.version"), "w").write("1.0.0")
        json.dump(
            {
                "adc_resolution": 12,
                "description": "BGT60TR13C FMCW Radar Sensor",
                "firmware_version": f"fyp-radar {git}",
                "sdk_version": "fyp bgt60_config (Infineon method, decoded)",
                "uuid": "0",
            },
            open(os.path.join(rdir, "meta.json"), "w"),
            indent=4,
        )
        np.save(os.path.join(rdir, "radar.npy"), F)
        np.save(os.path.join(cap, "radar_timestamps_us.npy"), tus)
        per = np.diff(tus) / 1e6 if len(tus) > 1 else np.array([0.0])
        info["radar"] = {
            "frames": int(F.shape[0]),
            "shape": list(F.shape),
            "frame_idx_gaps": int(np.sum(np.diff(idx) - 1)),
            "fifo_errors": sum(1 for _, h, _ in radar if h["flags"] & 1)
            + sum(1 for _, h, _ in radar if h["fstat"] & (1 << 23)),
            "late_timestamps": sum(1 for _, h, _ in radar if h["flags"] & 4),  # missed IRQ edge (fw 2026-12-11)
            "frame_period_mean_s": float(per.mean()),
            "frame_period_max_s": float(per.max()),
            "registers_match_python": fw_words == bc.to_words(regs),
        }

    # ---- PPG ----
    if ppg:
        info["ppg"] = ppg_build(ppg, logs, cap)

    # ---- IMU ----
    if imu:
        D = np.array([d for _, _, d in imu], dtype=np.int16).reshape(-1, 6)
        IT = np.array([t for t, _, _ in imu], dtype=np.int64)
        ST = np.array([h["sensortime"] for _, h, _ in imu], dtype=np.int64)
        TR = np.array([h["temp"] for _, h, _ in imu], dtype=np.int16)
        idir = os.path.join(cap, "Bmi270_00")
        os.makedirs(idir, exist_ok=True)
        np.save(os.path.join(idir, "imu.npy"), D)
        np.save(os.path.join(idir, "imu_timestamps_us.npy"), IT)
        np.save(os.path.join(idir, "imu_sensortime.npy"), ST)
        np.save(os.path.join(idir, "imu_temp_raw.npy"), TR)
        start = [l for l in logs if l.startswith("IMU started")]
        m = re.search(r"odr_code (\d+) acc_range (\d+) gyr_range (\d+)", start[-1] if start else "")
        odr_c, acc_c, gyr_c = (int(x) for x in m.groups()) if m else (8, 1, 2)  # bring-up firmware: fixed
        ACC_LSB_PER_G = 32768 / ACC_RANGE_G[acc_c]
        GYR_LSB_PER_DPS = 32768 / GYR_RANGE_DPS[gyr_c]
        json.dump(
            {
                "device": "BMI270",
                "odr_hz": IMU_ODR_HZ.get(odr_c),
                "acc_range_g": ACC_RANGE_G[acc_c],
                "gyr_range_dps": GYR_RANGE_DPS[gyr_c],
                "acc_lsb_per_g": ACC_LSB_PER_G,
                "gyr_lsb_per_dps": GYR_LSB_PER_DPS,
                "temp_degC": "raw/512 + 23",
                "sensortime_lsb_s": 39.0625e-6,
                "columns": ["ax", "ay", "az", "gx", "gy", "gz"],
                "units": "raw int16 (see scales)",
                "timestamps": "MCU TIM2 1 MHz (same clock as radar and PPG)",
                "firmware_log": start[-1] if start else "",
            },
            open(os.path.join(idir, "config.json"), "w"),
            indent=4,
        )
        with open(os.path.join(idir, "imu.csv"), "w", newline="") as f:
            f.write("t_s,t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c\n")
            for i in range(len(IT)):
                a = D[i, :3] / ACC_LSB_PER_G
                g = D[i, 3:] / GYR_LSB_PER_DPS
                f.write(
                    f"{(IT[i] - IT[0]) / 1e6:.6f},{IT[i]},{a[0]:.5f},{a[1]:.5f},{a[2]:.5f},"
                    f"{g[0]:.3f},{g[1]:.3f},{g[2]:.3f},{TR[i] / 512.0 + 23.0:.2f}\n"
                )
        iidx = [h["idx"] for _, h, _ in imu]
        dt = np.diff(IT) / 1e6 if len(IT) > 1 else np.array([0.0])
        info["imu"] = {
            "samples": int(D.shape[0]),
            "idx_gaps": int(np.sum(np.diff(iidx) - 1)) if len(iidx) > 1 else 0,
            "rate_hz": float((len(IT) - 1) / ((IT[-1] - IT[0]) / 1e6)) if len(IT) > 1 else 0.0,
            "dt_max_s": float(dt.max()),
            "polled": int(sum(1 for _, h, _ in imu if h["flags"] & 1)),
            "i2c_errors": int(sum(1 for _, h, _ in imu if h["flags"] & 2)),
        }
    json.dump(info, open(os.path.join(cap, "fyp_capture_info.json"), "w"), indent=2)
    return cap, info
