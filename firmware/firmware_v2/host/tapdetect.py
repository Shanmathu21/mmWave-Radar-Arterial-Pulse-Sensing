"""Tap-gesture detector - the same algorithm as the firmware's src/tap.c (firmware_v2/src/tap.c; keep the two in
step), for offline tuning and for finding the tap marks in other accelerometer streams (Polar H10, host/sync_h10.py).

  python host/tapdetect.py captures/<session folder>              replay with the thresholds the board used
  python host/tapdetect.py captures/<session folder> --jerk-mg 450 replay with other thresholds (what-if)

jerk(n) = |ax(n)-ax(n-1)| + |ay(n)-ay(n-1)| + |az(n)-az(n-1)| in milli-g.
tap      : jerk >= jerk_mg; samples within gap_min_ms of the tap start belong to the same tap (only the peak is kept)
movement : jerk >= jerk_mg / 2 outside a tap window; movement samples < lead_ms apart form one episode, and the
           stillness before a tap is measured to the start of its episode (the tap's own rising edge is not movement)
burst    : judged when nothing moved for after_ms after the last tap; accepted with exactly `count` taps, every
           gap <= gap_max_ms and >= quiet_ms without movement before the first tap.
The firmware runs the detector only while it waits for a gesture (ARMED); the replay runs it over the whole
session and marks which bursts fell inside a round.
"""

import argparse
import json
import os
import re
from dataclasses import dataclass, field

import numpy as np


@dataclass
class TapParams:
    """Tap detector thresholds (see the module docstring for what each one does).

    Attributes:
        count: Number of taps a burst must have to be accepted.
        jerk_mg: Jerk threshold for a tap, milli-g; half of it marks movement.
        gap_min_ms: Samples within this time of a tap start belong to the same tap.
        gap_max_ms: Largest allowed gap between consecutive taps of a burst.
        quiet_ms: Stillness required before the first tap.
        after_ms: Stillness after the last tap before the burst is judged.
        lead_ms: Movement samples closer together than this form one episode.
    """

    count: int = 3
    jerk_mg: float = 600
    gap_min_ms: float = 120
    gap_max_ms: float = 1200
    quiet_ms: float = 1500
    after_ms: float = 1200
    lead_ms: float = 100

    @classmethod
    def from_logs(cls, logs):
        """Parameters from the board's "CFG tap ..." log line (what the firmware actually used).

        Args:
            logs: Log lines from the board; the first one starting with "CFG tap " is parsed (integer key=value pairs).

        Returns:
            TapParams with the logged values (lead_ms 0 if the line has none), or the defaults if no such line exists.
        """
        line = next((l for l in logs if l.startswith("CFG tap ")), None)
        if not line:
            return cls()
        k = {a: int(b) for a, b in re.findall(r"(\w+)=(\d+)", line)}
        return cls(
            count=k["count"],
            jerk_mg=k["jerk_mg"],
            gap_min_ms=k["gap_min_ms"],
            gap_max_ms=k["gap_max_ms"],
            quiet_ms=k["quiet_ms"],
            after_ms=k["after_ms"],
            lead_ms=k.get("lead_ms", 0),  # firmware 2.0.0 had no lead
        )


@dataclass
class Burst:
    """One judged tap burst.

    Attributes:
        t_us: Tap start times (same clock as the input timestamps).
        peak_mg: Peak jerk of each tap, milli-g.
        quiet_before_ms: Stillness measured before the first tap.
        reason: Why the burst was rejected, or None if it was accepted.
    """

    t_us: list = field(default_factory=list)  # tap start times
    peak_mg: list = field(default_factory=list)
    quiet_before_ms: float = 0.0
    reason: str = None  # None = accepted

    @property
    def accepted(self):
        """True if the burst passed every check."""
        return self.reason is None


def jerk_mg(acc_mg):
    """Jerk as defined in the module docstring: sum of the absolute sample-to-sample changes of the three axes.

    Args:
        acc_mg: Acceleration, shape (N, 3), milli-g.

    Returns:
        Jerk, shape (N,), milli-g; the first element is 0.
    """
    j = np.zeros(len(acc_mg))
    j[1:] = np.abs(np.diff(acc_mg, axis=0)).sum(axis=1)
    return j


def detect(t_us, acc_mg, p: TapParams, max_events=8):
    """Run the detector sample by sample (mirrors tap_feed in the firmware).

    Args:
        t_us: Sample timestamps, microseconds.
        acc_mg: Acceleration, shape (N, 3), milli-g.
        p: Detector thresholds.
        max_events: At most this many tap times and peaks are stored per burst (all taps are still counted).

    Returns:
        List of Burst, one per judged burst (accepted and rejected), in time order.
    """
    t_us = np.asarray(t_us, dtype=np.int64)
    j = jerk_mg(np.asarray(acc_mg, dtype=float))
    out = []
    last_act = prev_act = ep_start = int(t_us[0]) if len(t_us) else 0
    n, ev_t, ev_p, quiet, win_open = 0, [], [], 0.0, False
    half = p.jerk_mg / 2.0

    def activity(t):
        """Record movement at time t; a gap of more than lead_ms since the last movement starts a new episode."""
        nonlocal last_act, prev_act, ep_start
        if t - last_act > p.lead_ms * 1000:
            prev_act, ep_start = last_act, t
        last_act = t

    for i in range(1, len(t_us)):
        t = int(t_us[i])
        if win_open and (t - ev_t[-1]) / 1000.0 >= p.gap_min_ms:
            win_open = False
        if j[i] >= p.jerk_mg:
            if win_open:
                if j[i] > ev_p[-1]:
                    ev_p[-1] = j[i]
            else:
                activity(t)
                if n == 0:
                    quiet = (ep_start - prev_act) / 1000.0
                if n < max_events:
                    ev_t.append(t)
                    ev_p.append(j[i])
                n += 1
                win_open = True
        elif j[i] >= half and not win_open:
            activity(t)
        # Judge the burst once a tap was seen, its window has closed and nothing has moved for after_ms.
        if n == 0 or win_open or (t - last_act) / 1000.0 < p.after_ms:
            continue
        b = Burst(t_us=list(ev_t), peak_mg=[float(x) for x in ev_p], quiet_before_ms=quiet)
        if n != p.count:
            b.reason = "wrong number of taps"
        elif quiet < p.quiet_ms:
            b.reason = "movement just before the first tap"
        elif any((ev_t[k] - ev_t[k - 1]) / 1000.0 > p.gap_max_ms for k in range(1, len(ev_t))):
            b.reason = "taps too far apart"
        out.append(b)
        n, ev_t, ev_p = 0, [], []
    return out


def load_board_imu(cap):
    """Load the board IMU accelerometer of a capture folder.

    Args:
        cap: Capture folder holding Bmi270_00/ (imu.npy, imu_timestamps_us.npy, config.json).

    Returns:
        (t_us, acc): timestamps as int64 microseconds, and acceleration (N, 3) in milli-g.
    """
    d = os.path.join(cap, "Bmi270_00")
    raw = np.load(os.path.join(d, "imu.npy")).astype(float)
    t = np.load(os.path.join(d, "imu_timestamps_us.npy")).astype(np.int64)
    cfg = json.load(open(os.path.join(d, "config.json")))
    return t, raw[:, :3] * (1000.0 / cfg["acc_lsb_per_g"])


def main():
    """Replay the detector over a session's IMU data and print its bursts next to the board's own decisions."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", help="session folder from fw2.py collect (holds session.json and session_imu/)")
    for name in ("count", "jerk_mg", "gap_min_ms", "gap_max_ms", "quiet_ms", "after_ms", "lead_ms"):
        ap.add_argument("--" + name.replace("_", "-"), type=float, default=None)
    a = ap.parse_args()
    sj = json.load(open(os.path.join(a.session, "session.json")))
    p = TapParams.from_logs(sj.get("tap_cfg_log", []))
    for name in ("count", "jerk_mg", "gap_min_ms", "gap_max_ms", "quiet_ms", "after_ms", "lead_ms"):
        v = getattr(a, name)
        if v is not None:
            setattr(p, name, int(v) if name == "count" else v)
    t, acc = load_board_imu(os.path.join(a.session, "session_imu"))
    rounds = [(r["start_t_us"], r["end_t_us"]) for r in sj["rounds"] if r.get("end_t_us")]
    t0 = t[0]
    print(f"parameters: {p}")
    print(f"{len(t)} IMU samples, {(t[-1] - t0) / 1e6:.1f} s")
    for b in detect(t, acc, p):
        inside = any(s <= b.t_us[0] <= e for s, e in rounds)
        print(
            f"  t={(b.t_us[0] - t0) / 1e6:8.2f} s  taps={len(b.t_us)}  peaks_mg={[round(x) for x in b.peak_mg]}  "
            f"quiet={b.quiet_before_ms:.0f} ms  {'ACCEPTED' if b.accepted else 'rejected: ' + b.reason}"
            f"{'  (inside a round: firmware ignores)' if inside else ''}"
        )
    print("board decisions (session.json):")
    for b in sj.get("tap_bursts", []):
        print(f"  t={(b['t_us'][0] - t0) / 1e6:8.2f} s  {b['result']}")


if __name__ == "__main__":
    main()
