"""Build a capture folder from a list of decoded packets (live USB stream or flash dump - same packets).

  <out>/<name><YYYYMMDD-HHMMSS>/
    meta.json, RadarIfxAvian_00/{config.json, format.version, meta.json, radar.npy}   Infineon Radar Fusion GUI layout
    radar_timestamps_us.npy
    Max86174_00/{ppg.npy (N,2) int32, ppg_tags.npy, ppg_timestamps_us.npy, ppg.csv, config.json}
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
ACC_RANGE_G = [2, 4, 8, 16]                      # BMI270 ACC_RANGE code -> +-g (bmi2_defs.h)
GYR_RANGE_DPS = [2000, 1000, 500, 250, 125]      # GYR_RANGE code -> +-deg/s
IMU_ODR_HZ = {6: 25, 7: 50, 8: 100, 9: 200, 10: 400}


def _kv(line):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", line)}


def radar_cfg_from_log(logs):
    """firmware v1: radar settings from the last "CFG radar ..." line (app_config.h values as compiled)."""
    lines = [l for l in logs if l.startswith("CFG radar")]
    if not lines:
        return dict(bc.REFERENCE_GUI)
    k = _kv(lines[-1])
    return dict(start_frequency_Hz=k["start_khz"] * 1e3, end_frequency_Hz=k["end_khz"] * 1e3,
                num_samples_per_chirp=k["samples"], num_chirps_per_frame=k["chirps"],
                rx_antennas=[i + 1 for i in range(3) if k["rx_mask"] >> i & 1],
                tx_antennas=[i + 1 for i in range(1) if k["tx_mask"] >> i & 1], tx_power_level=k["tx_power"],
                if_gain_dB=k["if_gain_db"], hp_cutoff_Hz=k["hp_hz"], aaf_cutoff_Hz=k["aaf_hz"],
                sample_rate_Hz=float(k["fs_hz"]), chirp_repetition_time_s=k["chirp_ns"] * 1e-9,
                frame_repetition_time_s=k["frame_ns"] * 1e-9, mimo_mode="off")


def build(packets, out_dir, name, started, source="usb", extra_info=None, cap_dir=None):
    """packets: iterable of (type, seq, t_us, payload) in arrival order. started: aware datetime.
    cap_dir: exact output folder (default <out_dir>/<name><date-time>). t_us may already be unwrapped (64-bit)."""
    logs = []
    unwrap = {k: fp.Unwrap32() for k in (3, 4, 5)}
    radar, ppg, imu = [], [], []
    fw_words, last_seq, gaps = [], {}, {}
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

    cap = cap_dir or os.path.join(out_dir, f"{name}{started.strftime('%Y%m%d-%H%M%S')}")
    os.makedirs(cap, exist_ok=True)
    try:
        git = subprocess.run(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    except OSError:
        git = "unknown"
    info = {"source": source, "git": git, "packet_seq_gaps": {fp.TYPES.get(k, k): v for k, v in gaps.items()},
            "firmware_logs": logs}
    if extra_info:
        info.update(extra_info)
    json.dump({"date_captured": started.strftime("%Y-%m-%dT%H:%M:%S%z"), "hostname": "unknown", "ifxdaq_version": "1.0.0",
               "machine": platform.machine(), "os": platform.system(), "os_version": "", "username": ""},
              open(os.path.join(cap, "meta.json"), "w"), indent=4)

    # ---- radar ----
    if radar:
        cfg = radar_cfg_from_log(logs)
        regs, ach = bc.generate(cfg, miso_hs=True)
        F = np.ascontiguousarray(np.stack([fp.deinterleave(raw, h["n_samples"], h["n_chirps"], bin(h["rx_mask"]).count("1"))
                                           for _, h, raw in radar]).astype(np.uint16))
        tus = np.array([t for t, _, _ in radar], dtype=np.int64)
        idx = [h["frame_idx"] for _, h, _ in radar]
        rdir = os.path.join(cap, "RadarIfxAvian_00")
        os.makedirs(rdir, exist_ok=True)
        json.dump({"device_config": {"fmcw_single_shape": {
            "aaf_cutoff_Hz": cfg["aaf_cutoff_Hz"], "chirp_repetition_time_s": ach["chirp_repetition_time_s"],
            "end_frequency_Hz": int(round(ach["end_frequency_Hz"])), "frame_repetition_time_s": ach["frame_repetition_time_s"],
            "hp_cutoff_Hz": cfg["hp_cutoff_Hz"], "if_gain_dB": ach["if_gain_dB"], "mimo_mode": cfg["mimo_mode"],
            "num_chirps_per_frame": cfg["num_chirps_per_frame"], "num_samples_per_chirp": cfg["num_samples_per_chirp"],
            "rx_antennas": cfg["rx_antennas"], "sample_rate_Hz": int(round(ach["sample_rate_Hz"])),
            "start_frequency_Hz": int(round(ach["start_frequency_Hz"])), "tx_antennas": cfg["tx_antennas"],
            "tx_power_level": cfg["tx_power_level"]}}}, open(os.path.join(rdir, "config.json"), "w"), indent=4)
        open(os.path.join(rdir, "format.version"), "w").write("1.0.0")
        json.dump({"adc_resolution": 12, "description": "BGT60TR13C FMCW Radar Sensor",
                   "firmware_version": f"fyp-radar {git}", "sdk_version": "fyp bgt60_config (Infineon method, decoded)",
                   "uuid": "0"}, open(os.path.join(rdir, "meta.json"), "w"), indent=4)
        np.save(os.path.join(rdir, "radar.npy"), F)
        np.save(os.path.join(cap, "radar_timestamps_us.npy"), tus)
        per = np.diff(tus) / 1e6 if len(tus) > 1 else np.array([0.0])
        info["radar"] = {"frames": int(F.shape[0]), "shape": list(F.shape), "frame_idx_gaps": int(np.sum(np.diff(idx) - 1)),
                         "fifo_errors": sum(1 for _, h, _ in radar if h["flags"] & 1) +
                         sum(1 for _, h, _ in radar if h["fstat"] & (1 << 23)),
                         "frame_period_mean_s": float(per.mean()), "frame_period_max_s": float(per.max()),
                         "registers_match_python": fw_words == bc.to_words(regs)}

    # ---- PPG ----
    if ppg:
        start = [l for l in logs if l.startswith("PPG started")][-1]
        kv = dict(re.findall(r"(fr_div|LED1|ADC_RGE|TINT)[= ]+(\d+)", start))
        fr_div = int(kv.get("fr_div", 512))
        t_frame = fr_div / 32768.0 * 1e6
        rows, tags, tsr = [], [], []
        for tint, h, tg, v in ppg:
            k = len(v) // 2
            for j in range(k):
                rows.append((v[2 * j], v[2 * j + 1])); tags.append((tg[2 * j], tg[2 * j + 1]))
                tsr.append(tint + j * t_frame)          # INTB edge = oldest frame in the packet (INTB latched)
        P = np.array(rows, dtype=np.int32).reshape(-1, 2)
        T = np.array(tags, dtype=np.uint8).reshape(-1, 2)
        PT = np.round(np.array(tsr)).astype(np.int64)
        pdir = os.path.join(cap, "Max86174_00")
        os.makedirs(pdir, exist_ok=True)
        np.save(os.path.join(pdir, "ppg.npy"), P)
        np.save(os.path.join(pdir, "ppg_tags.npy"), T)
        np.save(os.path.join(pdir, "ppg_timestamps_us.npy"), PT)
        adc_ua = fp.PPG_ADC_UA[int(kv.get("ADC_RGE", 3))]
        json.dump({"device": "MAX86174A", "frame_rate_nominal_hz": 32768.0 / fr_div, "fr_clk_div": fr_div,
                   "led": "LED1_DRV (green), driver A", "led_current_mA": int(kv.get("LED1", 0)) * 0.125,
                   "adc_full_scale_uA": adc_ua, "integration_time_us": fp.PPG_TINT_US[int(kv.get("TINT", 3))],
                   "columns": ["PPG1 = PD1", "PPG2 = PD2"],
                   "units": "ADC counts, 20-bit two's complement (positive full scale 524287)",
                   "timestamps": "MCU TIM2 1 MHz (same clock as radar and IMU)", "firmware_log": start},
                  open(os.path.join(pdir, "config.json"), "w"), indent=4)
        valid = ((T[:, 0] == 0) & (T[:, 1] == 6)).astype(int)
        with open(os.path.join(pdir, "ppg.csv"), "w", newline="") as f:
            f.write(f"# MAX86174A PPG, LED {int(kv.get('LED1', 0)) * 0.125} mA, ADC FS {adc_ua} uA; counts -> uA: x {adc_ua}/524288\n")
            f.write("t_s,t_us,ppg1_pd1,ppg2_pd2,tag1,tag2,valid\n")
            for i in range(len(PT)):
                f.write(f"{(PT[i] - PT[0]) / 1e6:.6f},{PT[i]},{P[i, 0]},{P[i, 1]},{T[i, 0]},{T[i, 1]},{valid[i]}\n")
        fidx = [h["frame_idx"] for _, h, _, _ in ppg]
        info["ppg"] = {"frames": int(P.shape[0]), "service_idx_gaps": int(np.sum(np.diff(fidx) - 1)) if len(fidx) > 1 else 0,
                       "ovf_samples": int(sum(h["ovf"] for _, h, _, _ in ppg)),
                       "i2c_errors": int(sum(1 for _, h, _, _ in ppg if h["flags"] & 2)),
                       "led1_compb": int(sum(1 for _, h, _, _ in ppg if h["status2"] & 1)),
                       "exp_ovf": int(sum(1 for _, h, _, _ in ppg if h["status1"] & 0x08)),
                       "bad_tags": int(np.sum(valid == 0))}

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
        odr_c, acc_c, gyr_c = (int(x) for x in m.groups()) if m else (8, 1, 2)   # bring-up firmware: fixed
        ACC_LSB_PER_G = 32768 / ACC_RANGE_G[acc_c]
        GYR_LSB_PER_DPS = 32768 / GYR_RANGE_DPS[gyr_c]
        json.dump({"device": "BMI270", "odr_hz": IMU_ODR_HZ.get(odr_c), "acc_range_g": ACC_RANGE_G[acc_c],
                   "gyr_range_dps": GYR_RANGE_DPS[gyr_c],
                   "acc_lsb_per_g": ACC_LSB_PER_G, "gyr_lsb_per_dps": GYR_LSB_PER_DPS,
                   "temp_degC": "raw/512 + 23", "sensortime_lsb_s": 39.0625e-6,
                   "columns": ["ax", "ay", "az", "gx", "gy", "gz"], "units": "raw int16 (see scales)",
                   "timestamps": "MCU TIM2 1 MHz (same clock as radar and PPG)",
                   "firmware_log": start[-1] if start else ""}, open(os.path.join(idir, "config.json"), "w"), indent=4)
        with open(os.path.join(idir, "imu.csv"), "w", newline="") as f:
            f.write("t_s,t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c\n")
            for i in range(len(IT)):
                a = D[i, :3] / ACC_LSB_PER_G
                g = D[i, 3:] / GYR_LSB_PER_DPS
                f.write(f"{(IT[i] - IT[0]) / 1e6:.6f},{IT[i]},{a[0]:.5f},{a[1]:.5f},{a[2]:.5f},"
                        f"{g[0]:.3f},{g[1]:.3f},{g[2]:.3f},{TR[i] / 512.0 + 23.0:.2f}\n")
        iidx = [h["idx"] for _, h, _ in imu]
        dt = np.diff(IT) / 1e6 if len(IT) > 1 else np.array([0.0])
        info["imu"] = {"samples": int(D.shape[0]), "idx_gaps": int(np.sum(np.diff(iidx) - 1)) if len(iidx) > 1 else 0,
                       "rate_hz": float((len(IT) - 1) / ((IT[-1] - IT[0]) / 1e6)) if len(IT) > 1 else 0.0,
                       "dt_max_s": float(dt.max()), "polled": int(sum(1 for _, h, _ in imu if h["flags"] & 1)),
                       "i2c_errors": int(sum(1 for _, h, _ in imu if h["flags"] & 2))}
    json.dump(info, open(os.path.join(cap, "fyp_capture_info.json"), "w"), indent=2)
    return cap, info
