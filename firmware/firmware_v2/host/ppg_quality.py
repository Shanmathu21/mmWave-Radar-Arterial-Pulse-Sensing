"""PPG signal-quality report for one or more capture folders (MAX86174A, firmware_v2 layout).

usage:  python host/ppg_quality.py <capture folder or captures/> [--csv out.csv] [--all-windows]

Finds every Max86174_00 folder below the path (duplicates from repeated flash collects are skipped) and prints
one row per recording. Metrics use 10 s windows (5 s hop); only "still" windows (wrist IMU gyro RMS < 3 dps)
are summarised, so recordings with different amounts of movement can be compared.

  dc%fs      median DC as % of ADC positive full scale (524287). Aim for about 20-80 %.
  pi%        perfusion index: pulse-band (0.6-4 Hz) 5-95 % peak-to-peak / DC, in %.
  noise_ppm  6-30 Hz RMS / DC, in ppm (above the pulse band: sensor, light and micro-motion noise).
  snr_db     20 log10(pulse p2p / 6-30 Hz RMS).
  sqi        spectral SQI: share of 0.5-5 Hz power within +-0.15 Hz of the pulse peak and +-0.2 Hz of its
             2nd harmonic (1 = clean periodic pulse). good% = share of still windows with sqi > 0.5.
  cm_corr    correlation of PD1 and PD2 6-30 Hz noise. Near +1 = the noise is in the light reaching both
             photodiodes (LED, ambient, contact), near 0 = independent electronic noise.
  hr         median pulse rate (bpm) from the spectral peak.
  h10_hr     median Polar H10 rate (bpm) over the same windows (60000 / mean RR of the beats in the window), when
             PolarH10/hr.csv is present (pc_sync_record.py / ppg_sweep.py --h10); pdN_hr_err = median |hr - h10_hr|.
  amb_*      only with the ambient slot (firmware_v2 2.2.0 amb=1, ppg_ambient.npy): ambient DC in % FS and the
             ambient 6-30 Hz RMS relative to the LED-on DC (ppm) - the part of noise_ppm that is room light.
  cfg        PPG settings that differ from the firmware defaults (config.json "settings"); the CSV has every field.
  flags      exposure-overflow / LED-compliance counts from fyp_capture_info.json, bad FIFO tags in %.
"""

import argparse
import glob
import hashlib
import json
import os
import warnings

import numpy as np

try:
    import fyp_proto as fp
except ImportError:  # run from another folder
    import sys

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import fyp_proto as fp

warnings.filterwarnings("ignore", category=RuntimeWarning)  # saturated / flat recordings give NaN metrics
FS_COUNTS = 524287.0  # MAX86174 20-bit positive full scale


def band(x, fs, lo, hi):
    """Return x (mean removed) band-limited to [lo, hi] Hz by zeroing the FFT bins outside the band."""
    X = np.fft.rfft(x - x.mean())
    f = np.fft.rfftfreq(len(x), 1 / fs)
    X[(f < lo) | (f > hi)] = 0
    return np.fft.irfft(X, len(x))


def capture_flags(rnd):
    """Return the "ppg" section of fyp_capture_info.json in the recording folder or its parent ({} if none)."""
    for d in (rnd, os.path.dirname(rnd)):
        p = os.path.join(d, "fyp_capture_info.json")
        if os.path.exists(p):
            try:
                return json.load(open(p)).get("ppg", {})
            except (OSError, ValueError):
                return {}
    return {}


def h10_rr(rnd):
    """Return (board_us arrival, rr_ms) arrays of the Polar H10 beats next to this recording, or None.

    Reads PolarH10/hr.csv (';' separated, one header line; column 0 board time in us, column 2 RR in ms) from the
    recording folder or its parent. Lines without an RR value are skipped.
    """
    for d in (rnd, os.path.dirname(rnd)):
        p = os.path.join(d, "PolarH10", "hr.csv")
        if os.path.exists(p):
            t, rr = [], []
            for line in open(p).read().splitlines()[1:]:
                f = line.split(";")
                if len(f) >= 3 and f[2]:
                    t.append(float(f[0]))
                    rr.append(float(f[2]))
            return (np.array(t), np.array(rr)) if t else None
    return None


def analyse(ppg_dir, all_windows=False):
    """Compute the signal-quality metrics of one recording (see the module docstring).

    Args:
        ppg_dir: a Max86174_00 folder; the IMU, H10 and capture-info files are looked up next to it.
        all_windows: summarise all windows, not only the still ones.

    Returns:
        One report row (dict keyed like COLS / AMB_COLS / SET_COLS), or None if the recording has fewer than
        640 samples or no usable window.
    """
    rnd = os.path.dirname(ppg_dir)
    cfg = json.load(open(os.path.join(ppg_dir, "config.json")))
    P = np.load(os.path.join(ppg_dir, "ppg.npy")).astype(float)
    T = np.load(os.path.join(ppg_dir, "ppg_tags.npy"))
    ts = np.load(os.path.join(ppg_dir, "ppg_timestamps_us.npy")).astype(float)
    if len(ts) < 640:
        return None
    fs = (len(ts) - 1) / (ts[-1] - ts[0]) * 1e6
    canon = cfg.get("frame_tag_order") or [0, 6]  # MEAS1 PD1 / PD2 tags (DS p.29-30)
    bad = ~np.all(T == np.array(canon, dtype=T.dtype), axis=1)
    amb_path = os.path.join(ppg_dir, "ppg_ambient.npy")
    A = np.load(amb_path).astype(float) if os.path.exists(amb_path) else None
    ref = h10_rr(rnd)
    gyro = None
    idir = os.path.join(rnd, "Bmi270_00")
    if os.path.exists(os.path.join(idir, "imu.npy")):
        I = np.load(os.path.join(idir, "imu.npy")).astype(float)
        it = np.load(os.path.join(idir, "imu_timestamps_us.npy")).astype(float)
        lsb = json.load(open(os.path.join(idir, "config.json"))).get("gyr_lsb_per_dps", 65.536)
        gyro = (it, I[:, 3:6] / lsb)

    # Replace frames with bad FIFO tags by linear interpolation over the good ones.
    X = P.copy()
    for c in (0, 1):
        g = ~bad
        if g.sum() > 10 and bad.any():
            X[bad, c] = np.interp(np.flatnonzero(bad), np.flatnonzero(g), X[g, c])
    pb = [band(X[:, c], fs, 0.6, 4.0) for c in (0, 1)]
    hf = [band(X[:, c], fs, 6.0, min(30.0, fs / 2 - 1)) for c in (0, 1)]
    ahf = [band(A[:, c], fs, 6.0, min(30.0, fs / 2 - 1)) for c in (0, 1)] if A is not None else None

    # ---- per-window metrics: 10 s windows, 5 s hop; FFT zero-padded to <= 0.05 Hz bin spacing ----
    n, hop = int(10 * fs), int(5 * fs)
    nfft = int(2 ** np.ceil(np.log2(fs / 0.05)))
    f = np.fft.rfftfreq(nfft, 1 / fs)
    wins = []
    for s in range(0, len(X) - n, hop):
        sl = slice(s, s + n)
        if bad[sl].mean() > 0.02:  # skip windows with more than 2 % bad tags
            continue
        motion = np.nan
        if gyro is not None:
            m = (gyro[0] >= ts[s]) & (gyro[0] <= ts[s + n - 1])
            if m.sum() > 10:
                g = gyro[1][m]
                motion = np.sqrt(((g - g.mean(0)) ** 2).sum(1).mean())
        row = {"motion": motion, "cm": np.corrcoef(hf[0][sl], hf[1][sl])[0, 1], "h10": np.nan}
        if ref is not None:
            m = (ref[0] >= ts[s]) & (ref[0] <= ts[s + n - 1])
            if m.sum() >= 5:
                row["h10"] = 60000.0 / ref[1][m].mean()
        for c in (0, 1):
            seg = X[sl, c]
            dc = abs(seg.mean())
            t = np.arange(n)
            y = seg - np.polyval(np.polyfit(t, seg, 1), t)
            S = np.abs(np.fft.rfft(y * np.hanning(n), nfft)) ** 2
            tot = S[(f >= 0.5) & (f <= 5)].sum()
            cand = (f >= 0.7) & (f <= 3.3)
            f0 = f[cand][np.argmax(S[cand])]
            pk = S[(np.abs(f - f0) <= 0.15) | (np.abs(f - 2 * f0) <= 0.2)].sum()
            ac = np.percentile(pb[c][sl], 95) - np.percentile(pb[c][sl], 5)
            nz = hf[c][sl].std()
            row[c] = dict(
                dc=dc,
                pi=100 * ac / dc if dc else np.nan,
                noise=1e6 * nz / dc if dc else np.nan,
                snr=20 * np.log10(ac / nz) if nz > 0 and ac > 0 else np.nan,
                sqi=pk / tot if tot > 0 else 0.0,
                hr=60 * f0,
                hr_err=abs(60 * f0 - row["h10"]),
            )
            if A is not None:
                row[c]["amb_dc"] = abs(A[sl, c].mean())
                row[c]["amb_noise"] = 1e6 * ahf[c][sl].std() / dc if dc else np.nan
        wins.append(row)
    if not wins:
        return None
    # ---- summary over the still windows (gyro RMS < 3 dps; windows without IMU data count as still) ----
    still = [w for w in wins if all_windows or not (w["motion"] >= 3.0)]
    use = still if len(still) >= 2 else wins
    fl = capture_flags(rnd)
    st = cfg.get("settings") or {}
    res = {
        "recording": os.path.relpath(rnd).replace("\\", "/"),
        "fs_hz": fs,
        "dur_s": (ts[-1] - ts[0]) / 1e6,
        "led_mA": cfg.get("led_current_mA"),
        "adc_uA": cfg.get("adc_full_scale_uA"),
        "tint_us": cfg.get("integration_time_us"),
        "still": f"{len(still)}/{len(wins)}",
        "cm_corr": float(np.nanmedian([w["cm"] for w in use])),
        "exp_ovf": fl.get("exp_ovf", ""),
        "led_compb": fl.get("led1_compb", ""),
        "bad_tag%": 100 * bad.mean(),
        "h10_hr": np.nanmedian([w["h10"] for w in use]),
        "cfg": (
            (" ".join(f"{k}={v}" for k, v in st.items() if fp.PPG_CFG_DEFAULTS.get(k) != v) or "defaults")
            if st
            else "unknown (folder built by the older capture_lib)"
        ),
    }
    for k in fp.PPG_CFG_DEFAULTS:
        res["set_" + k] = st.get(k, "")
    for c in (0, 1):
        k = f"pd{c + 1}_"
        v = lambda key: np.array([w[c][key] for w in use], dtype=float)
        res[k + "dc%fs"] = 100 * np.median([w[c]["dc"] for w in wins]) / FS_COUNTS
        res[k + "pi%"] = np.nanmedian(v("pi"))
        res[k + "noise_ppm"] = np.nanmedian(v("noise"))
        res[k + "snr_db"] = np.nanmedian(v("snr"))
        res[k + "sqi"] = np.nanmedian(v("sqi"))
        res[k + "good%"] = 100 * np.mean(v("sqi") > 0.5)
        res[k + "hr"] = np.nanmedian(v("hr"))
        res[k + "hr_err"] = np.nanmedian(v("hr_err"))
        if A is not None:
            res[k + "amb_dc%fs"] = 100 * np.median([w[c]["amb_dc"] for w in wins]) / FS_COUNTS
            res[k + "amb_noise_ppm"] = np.nanmedian(v("amb_noise"))
    return res


# Report columns: COLS always, AMB_COLS when any recording has the ambient slot, SET_COLS only in the CSV.
COLS = (
    [
        "recording",
        "fs_hz",
        "dur_s",
        "led_mA",
        "adc_uA",
        "tint_us",
        "still",
        "cm_corr",
        "exp_ovf",
        "led_compb",
        "bad_tag%",
        "h10_hr",
    ]
    + [f"pd{c}_{m}" for c in (1, 2) for m in ("dc%fs", "pi%", "noise_ppm", "snr_db", "sqi", "good%", "hr", "hr_err")]
    + ["cfg"]
)
AMB_COLS = [f"pd{c}_{m}" for c in (1, 2) for m in ("amb_dc%fs", "amb_noise_ppm")]
SET_COLS = ["set_" + k for k in fp.PPG_CFG_DEFAULTS]


def fmt(v):
    """Format a report value: "" for None, floats with 0 decimals when |v| >= 100 (else 2), anything else str()."""
    if v is None:
        return ""
    if isinstance(v, (float, np.floating)):
        return f"{v:.0f}" if abs(v) >= 100 else f"{v:.2f}"
    return str(v)


def main():
    """Analyse every Max86174_00 folder below the path (duplicates skipped) and print / save the report."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path")
    ap.add_argument("--csv")
    ap.add_argument("--all-windows", action="store_true", help="summarise all windows, not only still ones")
    a = ap.parse_args()
    seen, rows = set(), []
    for d in sorted(glob.glob(os.path.join(a.path, "**", "Max86174_00"), recursive=True)):
        try:  # duplicates from repeated flash collects: same first 400 PPG frames
            key = hashlib.md5(np.load(os.path.join(d, "ppg.npy"))[:400].tobytes()).hexdigest()
        except (OSError, ValueError):
            continue
        if key in seen:
            continue
        seen.add(key)
        r = analyse(d, a.all_windows)
        if r:
            rows.append(r)
    write_report(rows, a.csv)


def write_report(rows, csv_path=None):
    """Print the rows tab-separated; with csv_path also write them as CSV including every setting column."""
    cols = COLS[:-1] + (AMB_COLS if any(AMB_COLS[0] in r for r in rows) else []) + COLS[-1:]
    print("\t".join(cols))
    for r in rows:
        print("\t".join(fmt(r.get(c, "")) for c in cols))
    if csv_path:
        with open(csv_path, "w") as fh:
            fh.write(",".join(cols + SET_COLS) + "\n")
            for r in rows:
                fh.write(",".join(fmt(r.get(c, "")) for c in cols + SET_COLS) + "\n")


if __name__ == "__main__":
    main()
