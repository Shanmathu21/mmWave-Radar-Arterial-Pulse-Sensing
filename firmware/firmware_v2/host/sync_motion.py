"""Align a battery session with a Polar H10 log WITHOUT knocks or USB: match the footsteps / body movement that the
wrist IMU (board) and the chest accelerometer (H10) both feel.

Usage:
  python host/sync_motion.py captures/<session folder> --acc <H10 ..._ACC.txt> --ecg <H10 ..._ECG.txt> [--hr <..._HR.txt>]

Method: |acceleration| of each device on a 100 Hz grid, band-passed 0.8-6 Hz (steps and their harmonics; gravity and
posture removed, so the different mounting/orientation of wrist and chest does not matter), then
  1. coarse: normalised cross-correlation of the whole board session against the whole H10 log (FFT, every lag)
  2. fine: the same within +-1 s of the coarse lag, 1 ms steps + parabolic peak, on the whole session and on 20 s
     pieces with movement (each piece gives its own lag: their spread is the precision estimate)
  3. clock drift: a straight line lag(t) = lag0 + drift * t through the lags of the moving pieces (pieces more than
     30 ms off the line are dropped, e.g. one locked a step period away). Used when >= 3 pieces span >= 120 s and
     |drift| <= 300 ppm; otherwise offset only (the whole-session lag), as before.
Quality numbers in sync_motion.json: peak correlation, second-best peak (one step period away when walking - must be
clearly lower), lag spread of the pieces, drift fit (pieces used, span, residual). Sitting still gives no usable
peak; walking for ~1 min gives a sharp one. A static recording therefore needs a ~1 min walk at its START and at its
END (in the IMU-only minutes): the two walks give the offset and the drift. Walking / running recordings sync on
their own steps.
Expected accuracy: tens of ms at best (wrist vs chest movement, sensor filter delays) - fine for HR/HRV windows,
NOT for ECG-to-pulse timing (use pc_sync_record.py on USB for that). Radar-to-PPG timing on the board does not
depend on this: both are on the board clock.

Writes <session>/PolarH10/ (ecg.npy uV, ecg_timestamps_us.npy, acc.npy mg, acc_timestamps_us.npy, hr.csv, raw/ copies)
on the board clock, <session>/sync_motion.json, then runs align_streams.py (aligned/ in every round folder).
"""

import argparse
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import align_streams  # noqa: E402

FS = 100.0  # Hz, common grid of the two |acceleration| signals
BAND = (0.8, 6.0)  # Hz, band-pass: steps and their harmonics
PIECE_S = 20.0  # s, length of the pieces for the precision and drift estimates
PIECE_MIN_R = 0.4  # a moving piece counts for the precision and drift estimates from this correlation
DRIFT_MIN_PIECES = 3
DRIFT_MIN_SPAN_S = 120.0  # first to last piece used (board seconds)
DRIFT_MAX_PPM = 300.0  # two crystals are within ~100 ppm; more means a bad fit
DRIFT_OUTLIER_S = 0.030  # pieces further than this from the line are dropped (one at a time, worst first)


def load_h10(path, ncols):
    """Load a Polar Sensor Logger text file: 'phone timestamp;sensor timestamp [ns];values...'.

    The header line is skipped, and so are rows with fewer than 2 + ncols fields or non-numeric values.

    Args:
        path: Export file.
        ncols: Number of value columns after the two timestamps.

    Returns:
        (phone, ns, vals): phone timestamps as strings, sensor timestamps as int64 ns, values (N, ncols) as float.
    """
    phone, ns, vals = [], [], []
    with open(path) as f:
        next(f)
        for line in f:
            p = line.strip().split(";")
            if len(p) < 2 + ncols:
                continue
            try:
                v = [float(x) for x in p[2 : 2 + ncols]]
                n = int(p[1])
            except ValueError:
                continue
            phone.append(p[0])
            ns.append(n)
            vals.append(v)
    return phone, np.array(ns, dtype=np.int64), np.array(vals)


def band_mag(t_s, a, t0, t1):
    """Band-passed acceleration magnitude on the FS grid.

    Args:
        t_s: Sample times, s.
        a: Acceleration, shape (N, 3).
        t0, t1: Grid start and end, s.

    Returns:
        (grid, x): grid times and |a| with its mean removed and everything outside BAND zeroed in the FFT.
    """
    g = np.arange(t0, t1, 1 / FS)
    m = np.linalg.norm(np.column_stack([np.interp(g, t_s, a[:, k]) for k in range(3)]), axis=1)
    X = np.fft.rfft(m - m.mean())
    f = np.fft.rfftfreq(len(m), 1 / FS)
    X[(f < BAND[0]) | (f > BAND[1])] = 0
    return g, np.fft.irfft(X, len(m))


def ncc_all(xb, xh):
    """Normalised cross-correlation of xb (short) against every position in xh (long), computed with FFTs.

    Returns:
        r of length len(xh) - len(xb) + 1; r[k] pairs xb[0] with xh[k].
    """
    n, N = len(xb), len(xh)
    L = 1 << int(np.ceil(np.log2(N + n)))
    num = np.fft.irfft(np.fft.rfft(xh, L) * np.conj(np.fft.rfft(xb, L)), L)[: N - n + 1]
    c1 = np.r_[0, np.cumsum(xh)]
    c2 = np.r_[0, np.cumsum(xh**2)]
    s1 = c1[n:] - c1[:-n]
    s2 = c2[n:] - c2[:-n]
    den = np.sqrt(np.maximum(s2 - s1**2 / n, 1e-12) * np.sum((xb - xb.mean()) ** 2))
    return (num - s1 * xb.mean()) / den


def fine(gb, xb, gh, xh, centre, half=1.0, step=0.001):
    """Refine a lag by correlating xb with xh interpolated at gb + lag, for lags centre +- half in `step` s steps.

    Args:
        gb, xb: Board grid times (s) and signal.
        gh, xh: H10 grid times (s) and signal.
        centre: Lag to search around, s (H10 time = board time + lag).
        half: Half-width of the search, s.
        step: Lag step, s.

    Returns:
        (lag, r, r_far): the lag with parabolic peak refinement (s), its correlation coefficient, and the highest
        correlation more than 0.3 s from the peak (None if no lag is that far).
    """
    lags = np.arange(centre - half, centre + half, step)
    r = np.array([np.corrcoef(np.interp(gb + L, gh, xh), xb)[0, 1] for L in lags])
    i = int(np.nanargmax(r))
    d = 0.0
    if 0 < i < len(r) - 1:
        y0, y1, y2 = r[i - 1 : i + 2]
        den = y0 - 2 * y1 + y2
        d = 0.5 * (y0 - y2) / den if den else 0.0
    far = np.abs(lags - lags[i]) > 0.3
    return float(lags[i] + d * step), float(r[i]), float(np.nanmax(r[far])) if far.any() else None


def drift_fit(pieces):
    """Fit the clock drift: a straight line lag = lag0 + drift * board_s through the lags of the moving pieces.

    Uses the pieces with r >= PIECE_MIN_R and drops the worst piece while it is more than DRIFT_OUTLIER_S off the
    line. The fit is used only with at least DRIFT_MIN_PIECES pieces spanning DRIFT_MIN_SPAN_S and a drift within
    DRIFT_MAX_PPM.

    Args:
        pieces: Piece dicts with "board_s" ([start, end]), "lag_s" and "r".

    Returns:
        A dict with the fit and its quality; "used" False = keep the offset-only mapping ("why_not" says why).
    """
    P = [p for p in pieces if p["r"] >= PIECE_MIN_R]
    res = {"used": False, "pieces_moving": len(P), "pieces_used": 0}
    if len(P) < DRIFT_MIN_PIECES:
        res["why_not"] = f"{len(P)} moving pieces (need {DRIFT_MIN_PIECES})"
        return res
    t = np.array([0.5 * (p["board_s"][0] + p["board_s"][1]) for p in P])
    L = np.array([p["lag_s"] for p in P])
    keep = np.ones(len(P), bool)
    while keep.sum() >= DRIFT_MIN_PIECES:
        b, a = np.polyfit(t[keep], L[keep], 1)
        r = np.abs(L - (a + b * t))
        worst = int(np.argmax(np.where(keep, r, -1.0)))
        if r[worst] <= DRIFT_OUTLIER_S:
            break
        keep[worst] = False
    n = int(keep.sum())
    res["pieces_used"] = n
    res["dropped_board_s"] = [P[i]["board_s"] for i in np.flatnonzero(~keep)]
    if n < DRIFT_MIN_PIECES:
        res["why_not"] = f"only {n} pieces agree within {DRIFT_OUTLIER_S * 1000:.0f} ms (need {DRIFT_MIN_PIECES})"
        return res
    span = float(t[keep].max() - t[keep].min())
    resid = L[keep] - (a + b * t[keep])
    res.update(
        {
            "lag0_s": float(a),
            "drift_ppm": float(b * 1e6),
            "span_s": span,
            "residual_ms_std": float(np.std(resid) * 1000),
            "residual_ms_max": float(np.max(np.abs(resid)) * 1000),
        }
    )
    if span < DRIFT_MIN_SPAN_S:
        res["why_not"] = (
            f"moving pieces span only {span:.0f} s (need {DRIFT_MIN_SPAN_S:.0f} s: walk at the start AND the end)"
        )
    elif abs(b) * 1e6 > DRIFT_MAX_PPM:
        res["why_not"] = f"drift {b * 1e6:+.0f} ppm is implausible (limit {DRIFT_MAX_PPM:.0f})"
    else:
        res["used"] = True
    return res


def main():
    """Command-line entry point: find the lag (and drift), write the H10 data on the board clock, run align_streams."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("--acc", required=True)
    ap.add_argument("--ecg", required=True)
    ap.add_argument("--hr")
    a = ap.parse_args()
    sess = os.path.abspath(a.session)

    # Board IMU: session_imu/, or else the first round folder; acceleration in mg, time in s from its first sample.
    ib = os.path.join(sess, "session_imu", "Bmi270_00")
    if not os.path.isdir(ib):
        ib = os.path.join(sess, sorted(d for d in os.listdir(sess) if d.startswith("round"))[0], "Bmi270_00")
    cfg = json.load(open(os.path.join(ib, "config.json")))
    ab = np.load(os.path.join(ib, "imu.npy"))[:, :3] / cfg["acc_lsb_per_g"] * 1000.0
    tb_us = np.load(os.path.join(ib, "imu_timestamps_us.npy")).astype(np.int64)
    tb = (tb_us - tb_us[0]) / 1e6

    # H10 ACC, time in s from its first sample; band-passed |a| of both devices.
    _, ha_ns, ha = load_h10(a.acc, 3)
    th = (ha_ns - ha_ns[0]) / 1e9
    gh, xh = band_mag(th, ha, 0, th[-1])
    gb, xb = band_mag(tb, ab, 0, tb[-1])
    if len(xb) >= len(xh):
        sys.exit("the board session is longer than the H10 log: the H10 log must cover the whole session")

    # 1. Coarse lag over the whole H10 log, 2. fine lag on the whole session and on each moving piece.
    r_all = ncc_all(xb, xh)
    k = int(np.nanargmax(r_all))
    coarse = k / FS
    lag, r_pk, r_2nd = fine(gb, xb, gh, xh, coarse)

    pieces = []
    for s in np.arange(0, tb[-1] - PIECE_S + 1e-9, PIECE_S):
        sel = (gb >= s) & (gb < s + PIECE_S)
        if np.std(xb[sel]) < 15.0:  # mg: no movement in this piece
            continue
        L, r, r2 = fine(gb[sel], xb[sel], gh, xh, lag, half=0.5)
        pieces.append({"board_s": [float(s), float(s + PIECE_S)], "lag_s": L, "r": r, "second_r": r2})
    good = [p["lag_s"] for p in pieces if p["r"] >= PIECE_MIN_R]
    spread_ms = float(np.std(good) * 1000) if len(good) >= 2 else None
    ok = r_pk >= 0.4 and (r_2nd is None or r_pk - r_2nd >= 0.15)
    # 3. Clock drift from the pieces (offset only when the fit is not used).
    dfit = drift_fit(pieces)
    lag0, drift = (dfit["lag0_s"], dfit["drift_ppm"] * 1e-6) if dfit["used"] else (lag, 0.0)

    # h10_s = board_s + lag0 + drift * board_s
    #   ->  board_us = tb_us[0] + ((h10_ns - ha_ns[0]) / 1e3 - lag0 * 1e6) / (1 + drift)
    # (drift 0 = the offset-only mapping of earlier versions)
    def to_board(ns):
        """H10 sensor timestamps (ns) -> board microseconds (int64)."""
        h_us = (np.asarray(ns, dtype=np.int64) - ha_ns[0]) / 1e3
        return np.round(tb_us[0] + (h_us - lag0 * 1e6) / (1.0 + drift)).astype(np.int64)

    # Write <session>/PolarH10/: ECG, ACC, copies of the input files, and hr.csv with --hr.
    out = os.path.join(sess, "PolarH10")
    os.makedirs(os.path.join(out, "raw"), exist_ok=True)
    ephone, e_ns, ev = load_h10(a.ecg, 1)
    np.save(os.path.join(out, "ecg.npy"), ev[:, 0].astype(np.float32))
    np.save(os.path.join(out, "ecg_timestamps_us.npy"), to_board(e_ns))
    np.save(os.path.join(out, "acc.npy"), ha.astype(np.float32))
    np.save(os.path.join(out, "acc_timestamps_us.npy"), to_board(ha_ns))
    for p in (a.acc, a.ecg, a.hr):
        if p:
            shutil.copy2(p, os.path.join(out, "raw", os.path.basename(p)))
    if a.hr:  # HR rows carry only the PC time: map it via the ECG rows
        import datetime

        def pc_s(s):
            """ISO-format PC timestamp -> POSIX seconds."""
            return datetime.datetime.fromisoformat(s).timestamp()

        pe = np.array([pc_s(s) for s in ephone])
        fit = np.polyfit(e_ns.astype(np.float64) / 1e9 - e_ns[0] / 1e9, pe - pe[0], 1)
        rows = []
        with open(a.hr) as f:
            next(f)
            for line in f:
                p = line.strip().split(";")
                if len(p) < 2:
                    continue
                x = (pc_s(p[0]) - pe[0] - fit[1]) / fit[0]  # seconds after the first ECG sample, H10 clock
                rows.append((int(to_board([e_ns[0] + x * 1e9])[0]), p[1], p[2] if len(p) > 2 else ""))
        with open(os.path.join(out, "hr.csv"), "w", newline="") as f:
            f.write("board_us_approx;hr_bpm;rr_ms\n")
            for t_, hr, rr in rows:
                f.write(f"{t_};{hr};{rr}\n")

    # sync_motion.json, console summary, then the aligned tables.
    res = {
        "method": "wrist IMU |a| vs H10 chest ACC |a|, band 0.8-6 Hz, normalised cross-correlation",
        "mapping": "board_us = board_imu_t0_us + ((h10_ns - h10_acc_t0_ns) / 1e3 - lag0_s * 1e6) / (1 + drift_ppm * 1e-6)",
        "board_imu_t0_us": int(tb_us[0]),
        "h10_acc_t0_ns": int(ha_ns[0]),
        "lag_s": lag,
        "lag0_s": lag0,
        "drift_ppm": drift * 1e6,
        "clock": "offset + drift" if dfit["used"] else "offset only",
        "drift_fit": dfit,
        "coarse_lag_s": coarse,
        "peak_r": r_pk,
        "second_peak_r": r_2nd,
        "pieces": pieces,
        "piece_lag_spread_ms": spread_ms,
        "usable": bool(ok),
        "note": "accuracy tens of ms at best; HR/HRV windows yes, PTT/BP no. HR rows: PC arrival time mapped via "
        "the ECG rows (+ Bluetooth delay)",
        "h10_files": [a.acc, a.ecg, a.hr],
    }
    json.dump(res, open(os.path.join(sess, "sync_motion.json"), "w"), indent=1)
    print(f"lag {lag:.3f} s (board session start = {lag:.3f} s after the first H10 ACC sample)")
    print(f"peak r {r_pk:.3f}, next-best peak r {r_2nd:.3f}" if r_2nd is not None else f"peak r {r_pk:.3f}")
    for p in pieces:
        print(
            f"  board {p['board_s'][0]:5.0f}-{p['board_s'][1]:5.0f} s: lag {p['lag_s']:.3f} s "
            f"({1000 * (p['lag_s'] - lag):+5.0f} ms), r {p['r']:.2f}"
        )
    print(f"piece spread {spread_ms:.0f} ms std" if spread_ms is not None else "piece spread: too few moving pieces")
    if dfit["used"]:
        print(
            f"clock: offset + drift {dfit['drift_ppm']:+.1f} ppm from {dfit['pieces_used']} pieces over {dfit['span_s']:.0f} s "
            f"(residual {dfit['residual_ms_std']:.0f} ms std, {dfit['residual_ms_max']:.0f} ms max)"
        )
    else:
        print(f"clock: offset only - drift not corrected: {dfit['why_not']}")
    print("USABLE" if ok else "NOT RELIABLE: no clear single peak (too little shared movement?)")
    print(f"written: {out}, {os.path.join(sess, 'sync_motion.json')}")
    align_streams.align(sess)


if __name__ == "__main__":
    main()
