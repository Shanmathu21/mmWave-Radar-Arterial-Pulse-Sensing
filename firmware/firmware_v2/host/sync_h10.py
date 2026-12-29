"""Align Polar H10 data (ECG, accelerometer) to the board's clock using the tap sync marks of a session.

  python host/sync_h10.py captures/<session folder> --acc <H10 ACC file> [--ecg <H10 ECG file>]

Recording side (see README.md): the H10 streams ECG + ACC (accelerometer, 200 Hz best) to the Polar Sensor Logger
app; each tap gesture is made by knocking the wristband 3x against the H10 on the chest, so the same 3 impacts are
in the board IMU and in the H10 accelerometer. 4 gestures per session (before each round + the closing one).

Method:
  1. board marks = accepted tap gestures in session.json (first-tap times, MCU clock).
  2. H10 candidates = 3-tap bursts in the H10 ACC (same detector as the firmware, threshold adapted to the H10
     signal: median + 12 x MAD of its jerk).
  3. coarse offset: the H10 candidate/board mark pairing that explains the most marks (spacing of the marks is
     unique to the session, so the pattern locks).
  4. fine offset per mark: cross-correlation of the two jerk signals (1 kHz grid, +-150 ms) around the gesture.
  5. linear fit  h10_s = a * board_s + b  over all marks -> offset and clock drift (needs >= 2 marks).
Outputs <session>/h10/: sync.json (a, b, drift ppm, residual per mark), acc + ecg on the board clock, and
<round>/PolarH10/ecg.npy + ecg_timestamps_us.npy in every round folder (same clock as radar_timestamps_us.npy).

File format: Polar Sensor Logger text export (';' separated; columns "Phone timestamp", "sensor timestamp [ns]",
"X [mg]", "Y [mg]", "Z [mg]" / "ecg [uV]"). Columns are matched by name, so similar CSV exports also work; if a
file is not recognised the script lists the columns it found. Not yet checked against a real H10 file.
"""

import argparse
import csv
import json
import os

import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tapdetect as td  # noqa: E402


def read_table(path):
    """Read a ';' or ',' separated text table; the separator is the one more frequent in the header line.

    Returns:
        (cols, rows): the stripped column names and the remaining rows as lists of strings.
    """
    with open(path, newline="", encoding="utf-8-sig") as f:
        head = f.readline()
        delim = ";" if head.count(";") >= head.count(",") else ","
        f.seek(0)
        rows = list(csv.reader(f, delimiter=delim))
    cols = [c.strip() for c in rows[0]]
    return cols, rows[1:]


def col(cols, *keys, required=True):
    """Index of the first column whose name starts with or contains a key (case-insensitive, keys tried in order).

    Returns:
        The column index, or None if nothing matches and required is False.

    Raises:
        SystemExit: If nothing matches and required is True (the message lists the columns found).
    """
    for k in keys:
        for i, c in enumerate(cols):
            if c.lower().startswith(k.lower()) or k.lower() in c.lower():
                return i
    if required:
        raise SystemExit(f"column {keys} not found; columns are: {cols}")
    return None


def load_h10(path, kind):
    """Load a Polar Sensor Logger (or similar) export.

    Time comes from the "sensor timestamp" column (ns) or, without it, a "timestamp [ms]" / "timestamp" column
    (ms). Rows that are too short or not numeric are skipped; the result is sorted by time.

    Args:
        path: Export file.
        kind: "acc" for the X/Y/Z columns, anything else for the ECG column.

    Returns:
        (t_s, values, phone): times in seconds (float64) on the H10 sensor clock, values (N, k) as float, and the
        phone timestamps as strings (None without a phone timestamp column).
    """
    cols, rows = read_table(path)
    it = col(cols, "sensor timestamp", required=False)
    scale = 1e-9
    if it is None:
        it, scale = col(cols, "timestamp [ms]", "timestamp"), 1e-3
    ip = col(cols, "phone timestamp", required=False)
    idx = [col(cols, "x"), col(cols, "y"), col(cols, "z")] if kind == "acc" else [col(cols, "ecg")]
    t, v, ph = [], [], []
    for r in rows:
        if len(r) <= max(idx + [it]):
            continue
        try:
            t.append(float(r[it]) * scale)
            v.append([float(r[i]) for i in idx])
        except ValueError:
            continue
        if ip is not None:
            ph.append(r[ip])
    t, v = np.array(t), np.array(v)
    o = np.argsort(t, kind="stable")
    return t[o], v[o], ([ph[i] for i in o] if ph else None)


def jerk_on_grid(t_s, acc_mg, t0, t1, fs=1000.0):
    """Jerk of acc_mg (tapdetect.jerk_mg) linearly resampled onto a uniform fs grid from t0 to t1 (0 outside).

    Returns:
        (grid, jerk): grid times in seconds and the resampled jerk in milli-g.
    """
    g = np.arange(t0, t1, 1 / fs)
    j = td.jerk_mg(acc_mg)
    return g, np.interp(g, t_s, j, left=0, right=0)


def fine_offset(tb, ab, th, ah, mark_b, off0, max_lag=0.15):
    """Refine the H10-minus-board offset around one gesture by cross-correlating the jerk signals.

    Both jerk signals are taken on a 1 kHz grid from 1 s before to 2 s after the mark, standardised, and correlated
    at lags of +-max_lag in 1 ms steps; the peak is refined by parabolic interpolation.

    Args:
        tb, ab: Board IMU times (s) and acceleration (N, 3) in milli-g.
        th, ah: H10 times (s, sensor clock) and acceleration (N, 3) in milli-g.
        mark_b: Gesture time on the board clock, s.
        off0: Coarse H10-minus-board offset, s.
        max_lag: Largest lag searched around off0, s.

    Returns:
        (offset, peak): the refined offset in seconds and the correlation peak divided by the grid length.
    """
    w0, w1 = mark_b - 1.0, mark_b + 2.0
    g, jb = jerk_on_grid(tb, ab, w0, w1)
    _, jh = jerk_on_grid(th - off0, ah, w0, w1)
    jb = (jb - jb.mean()) / (jb.std() + 1e-12)
    jh = (jh - jh.mean()) / (jh.std() + 1e-12)
    n = int(max_lag * 1000)
    lags = np.arange(-n, n + 1)
    c = np.array([np.dot(jb[max(0, -l) : len(jb) - max(0, l)], jh[max(0, l) : len(jh) - max(0, -l)]) for l in lags])
    k = int(np.argmax(c))
    frac = 0.0
    if 0 < k < len(c) - 1:  # parabolic peak interpolation
        den = c[k - 1] - 2 * c[k] + c[k + 1]
        frac = 0.5 * (c[k - 1] - c[k + 1]) / den if den else 0.0
    return off0 + (lags[k] + frac) / 1000.0, float(c[k] / len(jb))


def main():
    """Command-line entry point: match the tap marks, fit the clock mapping, write the H10 data on the board clock."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("--acc", required=True, help="H10 accelerometer export")
    ap.add_argument("--ecg", help="H10 ECG export (optional)")
    a = ap.parse_args()

    # 1. Board marks: accepted tap gestures (first-tap times, board clock, s).
    sj = json.load(open(os.path.join(a.session, "session.json")))
    marks = [s for s in sj["sync_marks"] if not s["virtual"]]
    if not marks:  # timed mode: knocks found offline in the PRE / POST minutes
        marks = [g for g in sj.get("offline_tap_gestures", []) if g.get("sync_candidate")]
    if not marks:
        raise SystemExit("no tap sync marks / knocks in this recording")
    mb = np.array([m["t_us"][0] for m in marks]) / 1e6
    tb_us, ab = td.load_board_imu(os.path.join(a.session, "session_imu"))
    tb = tb_us / 1e6

    # 2. H10 candidates: knock clusters in the H10 accelerometer.
    th, ah, phone = load_h10(a.acc, "acc")
    jh = td.jerk_mg(ah)
    med = np.median(jh)
    # threshold: median + 12 x MAD of the H10 jerk (MAD scaled by 1.4826), at least 50 mg
    thr = med + 12 * 1.4826 * np.median(np.abs(jh - med))
    p = td.TapParams(jerk_mg=max(thr, 50.0), quiet_ms=500)
    cand = [b for b in td.detect((th * 1e6).astype(np.int64), ah, p) if len(b.t_us) >= 2]  # knock clusters
    ch = np.array([b.t_us[0] / 1e6 for b in cand])
    print(
        f"board: {len(mb)} sync marks; H10: {len(th)} ACC samples ({1 / np.median(np.diff(th)):.0f} Hz), "
        f"jerk threshold {p.jerk_mg:.0f} mg, {len(ch)} knock-cluster candidates"
    )
    if not len(ch):
        raise SystemExit("no 3-tap bursts found in the H10 accelerometer - were the taps made against the H10?")

    # 3. Coarse offset: try every candidate/mark pairing; score = marks with a candidate within 0.3 s, then the
    #    smaller summed distance.
    best = None
    for i in range(len(mb)):
        for j in range(len(ch)):
            off = ch[j] - mb[i]
            d = np.array([np.min(np.abs(ch - (m + off))) for m in mb])
            score = (int(np.sum(d < 0.3)), -float(np.sum(d[d < 0.3])))
            if best is None or score > best[0]:
                best = (score, off, d)
    (nmatch, _), off0, d = best
    print(f"coarse: {nmatch}/{len(mb)} marks matched, offset {off0:.3f} s")
    if nmatch < min(2, len(mb)):
        raise SystemExit("could not match the tap pattern - check the files belong to this session")

    # 4. Fine offset per matched mark, then 5. the linear fit h10_s = a * board_s + b (offset only with one mark).
    rows, fit_b, fit_h = [], [], []
    for m, di in zip(mb, d):
        if di >= 0.3:
            rows.append({"board_s": m, "matched": False})
            continue
        off, q = fine_offset(tb, ab, th, ah, m, off0 + 0.0)
        fit_b.append(m)
        fit_h.append(m + off)
        rows.append({"board_s": m, "matched": True, "offset_s": off, "xcorr_peak": q})
    fit_b, fit_h = np.array(fit_b), np.array(fit_h)
    if len(fit_b) >= 2:
        A = np.vstack([fit_b, np.ones_like(fit_b)]).T
        (ka, kb), *_ = np.linalg.lstsq(A, fit_h, rcond=None)
    else:
        ka, kb = 1.0, float(fit_h[0] - fit_b[0])
    res_ms = (fit_h - (ka * fit_b + kb)) * 1e3
    for r in rows:
        if r["matched"]:
            r["residual_ms"] = float((r["board_s"] + r["offset_s"] - (ka * r["board_s"] + kb)) * 1e3)
    print(
        f"fit: h10 = a * board + b, a = {ka:.9f} (drift {(ka - 1) * 1e6:+.1f} ppm), b = {kb:.6f} s; "
        f"residuals {np.round(res_ms, 2).tolist()} ms"
    )

    def to_board_us(t_h10_s):
        """H10 sensor-clock seconds -> board microseconds (inverse of the fit)."""
        return np.round((t_h10_s - kb) / ka * 1e6).astype(np.int64)

    # Outputs: <session>/h10/ (ACC, sync.json; ECG with --ecg) and, with --ecg, <round>/PolarH10/ ECG for every
    # round that has an end time.
    out = os.path.join(a.session, "h10")
    os.makedirs(out, exist_ok=True)
    np.save(os.path.join(out, "acc_mg.npy"), ah)
    np.save(os.path.join(out, "acc_board_timestamps_us.npy"), to_board_us(th))
    info = {
        "a": ka,
        "b_s": kb,
        "drift_ppm": (ka - 1) * 1e6,
        "marks": rows,
        "max_abs_residual_ms": float(np.max(np.abs(res_ms))),
        "acc_file": os.path.abspath(a.acc),
        "h10_tap_threshold_mg": p.jerk_mg,
        "mapping": "board_us = (h10_sensor_s - b_s) / a * 1e6",
    }
    if phone:
        info["phone_first_last"] = [phone[0], phone[-1]]
    if a.ecg:
        te, ve, _ = load_h10(a.ecg, "ecg")
        eb = to_board_us(te)
        np.save(os.path.join(out, "ecg_uV.npy"), ve[:, 0])
        np.save(os.path.join(out, "ecg_board_timestamps_us.npy"), eb)
        info["ecg_file"] = os.path.abspath(a.ecg)
        for r in sj["rounds"]:
            if not r.get("end_t_us"):
                continue
            sel = (eb >= r["start_t_us"]) & (eb <= r["end_t_us"])
            d_ = os.path.join(a.session, r["folder"], "PolarH10")
            os.makedirs(d_, exist_ok=True)
            np.save(os.path.join(d_, "ecg.npy"), ve[sel, 0])
            np.save(os.path.join(d_, "ecg_timestamps_us.npy"), eb[sel])
            print(f"  {r['folder']}: {int(sel.sum())} ECG samples")
    json.dump(info, open(os.path.join(out, "sync.json"), "w"), indent=2)
    print(f"written: {out}")
    if len(fit_b) < 2:
        print("WARNING: only one mark matched - offset only, no drift correction")


if __name__ == "__main__":
    main()
