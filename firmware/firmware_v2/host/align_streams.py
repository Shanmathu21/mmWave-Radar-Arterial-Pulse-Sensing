"""Put every stream of one capture on ONE timeline: the radar frames (200 frames/s since the 2026-12-11 settings).

Usage:  python host/align_streams.py <capture folder>
        (a pcsync_* folder, or a session folder with roundN_*/ subfolders - each round is aligned separately;
        pc_sync_record.py runs this by itself after it has put the H10 on the board clock)

One row per radar frame. Row time = that frame's MCU TIM2 time (radar_timestamps_us.npy). All other streams are
already on the same board clock (PPG / IMU timestamped by the MCU; H10 mapped by pc_sync_record.py), and are
interpolated at the radar frame times from their own sample times:
  PPG  (2 ch, ADC counts)        linear
  IMU  (acc mg, gyro deg/s)      linear
  H10 ECG (uV, 130 Hz)           cubic (Catmull-Rom = Keys a = -0.5): 130 -> 200 Hz needs more than linear
  H10 ACC (mg, 200 Hz)           linear
A value is NaN where its stream has no sample within 1.5 of its own sample periods (a gap, or outside that
stream's recording). The radar data is not touched: column radar_frame is the index into radar.npy.
Interpolation rounds sharp peaks slightly - take beat times (R peak, PPG foot, radar pulse) from the native files.

Writes <round>/aligned/aligned.npz (t_us, radar_frame, data, columns), aligned.csv (same table), info.json.
"""

import argparse
import glob
import json
import os
import sys

import numpy as np

GAP_FACTOR = 1.5  # NaN where a stream's neighbouring samples are more than this many median periods apart


def _period(ts):
    """Median sample period of the timestamps ts (0.0 with fewer than two samples)."""
    d = np.diff(ts)
    return float(np.median(d)) if len(d) else 0.0


def _gap_mask(ts, t, per):
    """True where t is inside the stream and its two neighbouring samples are at most GAP_FACTOR periods apart."""
    ok = (t >= ts[0]) & (t <= ts[-1])
    i = np.clip(np.searchsorted(ts, t, side="right"), 1, len(ts) - 1)
    return ok & ((ts[i] - ts[i - 1]) <= GAP_FACTOR * per)


def interp_linear(ts, v, t):
    """Linear interpolation of a stream at the times t.

    Args:
        ts: Sample times of the stream (increasing).
        v: Sample values, shape (N,) or (N, k).
        t: Times to interpolate at, same units as ts.

    Returns:
        Array (len(t), k) of float64; NaN outside the stream and across gaps (see _gap_mask).
    """
    ts = np.asarray(ts, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64).reshape(len(ts), -1)
    out = np.column_stack([np.interp(t, ts, v[:, k]) for k in range(v.shape[1])])
    out[~_gap_mask(ts, t, _period(ts))] = np.nan
    return out


def interp_cubic(ts, v, t):
    """Cubic (Catmull-Rom) interpolation of a stream at the times t.

    Interpolates between the two neighbouring samples with the local parameter u taken from their own times; the
    outer control points are clamped at the first and last sample.

    Args:
        ts: Sample times of the stream (increasing).
        v: Sample values, shape (N,) or (N, k).
        t: Times to interpolate at, same units as ts.

    Returns:
        Array (len(t), k) of float64; NaN outside the stream and across gaps (see _gap_mask).
    """
    ts = np.asarray(ts, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64).reshape(len(ts), -1)
    n = len(ts)
    i = np.clip(np.searchsorted(ts, t, side="right") - 1, 0, n - 2)
    u = np.clip((t - ts[i]) / (ts[i + 1] - ts[i]), 0.0, 1.0)[:, None]
    p0, p1, p2, p3 = (v[np.clip(i + k, 0, n - 1)] for k in (-1, 0, 1, 2))
    out = p1 + 0.5 * u * (p2 - p0 + u * (2 * p0 - 5 * p1 + 4 * p2 - p3 + u * (3 * (p1 - p2) + p3 - p0)))
    out[~_gap_mask(ts, t, _period(ts))] = np.nan
    return out


def _rounds(cap):
    """Folders to align: cap itself if it holds radar_timestamps_us.npy, otherwise its round*/ folders that do."""
    if os.path.exists(os.path.join(cap, "radar_timestamps_us.npy")):
        return [cap]
    return sorted(
        d for d in glob.glob(os.path.join(cap, "round*")) if os.path.exists(os.path.join(d, "radar_timestamps_us.npy"))
    )


def _load(path_t, path_v):
    """(timestamps as int64, values) if both .npy files exist, otherwise (None, None)."""
    if os.path.exists(path_t) and os.path.exists(path_v):
        return np.load(path_t).astype(np.int64), np.load(path_v)
    return None, None


def align_round(rnd, h10_dir):
    """Interpolate every stream of one round at its radar frame times and write the aligned table.

    Args:
        rnd: Round (or capture) folder holding radar_timestamps_us.npy and the Max86174_00/ and Bmi270_00/ folders.
        h10_dir: Folder with the H10 ECG/ACC files already on the board clock, or None.

    Returns:
        (out, info): the output folder <rnd>/aligned and the info dict also written to info.json.
    """
    t_r = np.load(os.path.join(rnd, "radar_timestamps_us.npy")).astype(np.int64)
    t0 = int(t_r[0])
    t = (t_r - t0).astype(np.float64)  # relative times keep float64 exact to the microsecond
    cols, blocks, info = [], [], {"rows": int(len(t_r))}
    per_r = _period(t_r)
    info["radar"] = {
        "frames": int(len(t_r)),
        "frame_period_us_median": per_r,
        "frame_rate_hz": 1e6 / per_r if per_r else None,
        "frames_missing": int(np.sum(np.round(np.diff(t_r) / per_r) - 1)) if per_r else 0,
    }

    def add(name, ts, v, labels, method, scale=None):
        """Append one stream's columns: interpolated (optionally scaled), or all NaN with fewer than 4 samples."""
        if ts is None or len(ts) < 4:
            blocks.append(np.full((len(t), len(labels)), np.nan))
            info[name] = {"present": False}
        else:
            v = np.asarray(v, dtype=np.float64).reshape(len(ts), -1)
            if scale is not None:
                v = v * scale
            f = interp_cubic if method == "cubic" else interp_linear
            a = f(ts - t0, v, t)
            blocks.append(a)
            per = _period(ts)
            info[name] = {
                "present": True,
                "method": method,
                "native_rate_hz": 1e6 / per if per else None,
                "native_samples": int(len(ts)),
                "rows_nan": int(np.isnan(a[:, 0]).sum()),
            }
        cols.extend(labels)

    # Streams: PPG, IMU (scaled to mg and deg/s), H10 ECG and ACC
    tp, vp = _load(
        os.path.join(rnd, "Max86174_00", "ppg_timestamps_us.npy"), os.path.join(rnd, "Max86174_00", "ppg.npy")
    )
    add("ppg", tp, vp, ["ppg1_counts", "ppg2_counts"], "linear")

    ti, vi = _load(os.path.join(rnd, "Bmi270_00", "imu_timestamps_us.npy"), os.path.join(rnd, "Bmi270_00", "imu.npy"))
    scale = None
    if ti is not None:
        c = json.load(open(os.path.join(rnd, "Bmi270_00", "config.json")))
        scale = np.array([1000.0 / c["acc_lsb_per_g"]] * 3 + [1.0 / c["gyr_lsb_per_dps"]] * 3)
    add(
        "imu",
        ti,
        vi,
        ["imu_ax_mg", "imu_ay_mg", "imu_az_mg", "imu_gx_dps", "imu_gy_dps", "imu_gz_dps"],
        "linear",
        scale,
    )

    te, ve = (
        _load(os.path.join(h10_dir, "ecg_timestamps_us.npy"), os.path.join(h10_dir, "ecg.npy"))
        if h10_dir
        else (None, None)
    )
    add("h10_ecg", te, ve, ["h10_ecg_uV"], "cubic")
    ta, va = (
        _load(os.path.join(h10_dir, "acc_timestamps_us.npy"), os.path.join(h10_dir, "acc.npy"))
        if h10_dir
        else (None, None)
    )
    add("h10_acc", ta, va, ["h10_ax_mg", "h10_ay_mg", "h10_az_mg"], "linear")
    info["h10_source"] = h10_dir

    # Output: aligned.npz, aligned.csv (';' separated, empty field = NaN), info.json
    data = np.hstack(blocks).astype(np.float32)
    out = os.path.join(rnd, "aligned")
    os.makedirs(out, exist_ok=True)
    frame = np.arange(len(t_r), dtype=np.int64)
    np.savez(os.path.join(out, "aligned.npz"), t_us=t_r, radar_frame=frame, data=data, columns=np.array(cols))
    with open(os.path.join(out, "aligned.csv"), "w", newline="") as f:
        f.write("t_us;radar_frame;" + ";".join(cols) + "\n")
        for k in range(len(t_r)):
            f.write(f"{t_r[k]};{k};" + ";".join("" if np.isnan(x) else f"{x:.6g}" for x in data[k]) + "\n")
    info.update(
        {
            "timeline": "radar frames, MCU TIM2 microseconds (board clock)",
            "columns": cols,
            "nan": f"no native sample within {GAP_FACTOR} sample periods",
            "files": ["aligned.npz", "aligned.csv"],
        }
    )
    json.dump(info, open(os.path.join(out, "info.json"), "w"), indent=1)
    return out, info


def align(cap):
    """Align every round of a capture and print a summary per round.

    The H10 data are taken from the round's PolarH10/ folder, or else from the capture's PolarH10/ folder.

    Args:
        cap: A pcsync_* capture folder, or a session folder with roundN_*/ subfolders.

    Returns:
        List of the info dicts of the aligned rounds; empty if no radar timestamps were found.
    """
    cap = os.path.abspath(cap)
    rounds = _rounds(cap)
    if not rounds:
        print(f"align: no radar_timestamps_us.npy in {cap} or its round*/ folders")
        return []
    res = []
    for rnd in rounds:
        h10 = next(
            (
                d
                for d in (os.path.join(rnd, "PolarH10"), os.path.join(cap, "PolarH10"))
                if os.path.exists(os.path.join(d, "ecg_timestamps_us.npy"))
            ),
            None,
        )
        out, info = align_round(rnd, h10)
        r = info["radar"]
        parts = [
            (
                f"{k} {info[k]['native_rate_hz']:.2f} Hz ({info[k]['rows_nan']} NaN rows)"
                if info[k]["present"]
                else f"{k} -"
            )
            for k in ("ppg", "imu", "h10_ecg", "h10_acc")
        ]
        print(
            f"aligned {info['rows']} radar frames at {r['frame_rate_hz']:.3f} Hz "
            f"({r['frames_missing']} missing): " + ", ".join(parts)
        )
        print(f"written: {out}")
        res.append(info)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    a = ap.parse_args()
    sys.exit(0 if align(a.folder) else 1)
