"""Split one firmware-v2 battery recording into per-round capture folders + session.json.

The recording is either timed (PRE + main + POST) or a tap session. Timed mode: one round "main"; any H10 sync
knocks made in the PRE / POST phases are found here offline (same detector as the firmware, host/tapdetect.py) and
listed in session.json -> offline_tap_gestures. Without knocks (sync walks, the field protocol from 2026-12-11) the
H10 is aligned by host/sync_motion.py.

Firmware 2.4.0 (2026-12-16): main = 30 s sync_start + activity + 30 s sync_end, all sensors, marked by "PHASE" log
lines; knocks in sync_start / sync_end count as phase "pre" / "post" (so sync_h10.py works unchanged) and the
phase times are in session.json -> phases (crop round1_main to the activity with them).

All times are the MCU TIM2 1 MHz clock, unwrapped to 64 bit ONCE for the whole session, so session.json,
session_imu/ and every roundN_*/ folder share one time axis (also past the 71.6-minute 32-bit wrap).
"""

import json
import os
import re

import numpy as np

import capture_lib
import fyp_proto as fp
import tapdetect as td

VDDA_WARN_MV = 3200  # below this the 3V3 LDO is clearly in dropout (radar VDDLF < 3.3 V, see app_config.h)

# Firmware log lines parsed by build_session().
R_ROUND_START = re.compile(r"ROUND k=(\d+) start name=(\S+) dur_s=(\d+)")
R_ROUND_END = re.compile(r"ROUND k=(\d+) end reason=(.+) elapsed_ms=(\d+)")
R_SYNC = re.compile(r"SYNC k=(\d+) virtual=(\d) t_us=([\d,]+)")
R_BURST = re.compile(r"TAP burst k=(\d+) n=(\d+) quiet_ms=(\d+) t_us=([\d,]*) mg=([\d,]*) result=(.+)")
R_PWR = re.compile(r"PWR vdda_mv=(-?\d+) pvd_low=(\d)")
R_PHASE = re.compile(r"PHASE (\S+) start_s=(\d+) dur_s=(\d+)")
R_END = re.compile(r"SESSION end reason=(.+) rounds_done=(\d+)/(\d+) sync_marks=(\d+)")


def is_session(part):
    """Return True if the packet list contains a "SESSION started" log line (a firmware-v2 session recording)."""
    return any(pk[0] == 2 and pk[3].startswith(b"SESSION started") for pk in part)


def _unwrap(part):
    """Return the packets with t_us unwrapped to 64 bit by a single Unwrap32 for the whole list."""
    u = fp.Unwrap32()
    return [(typ, seq, u(ts), pl) for typ, seq, ts, pl in part]


def _to64(raw, ref64):
    """Convert a raw 32-bit TIM2 value logged inside a line to 64 bit, using the (slightly later) packet time ref64."""
    return int(ref64 - ((ref64 - int(raw)) % (1 << 32)))


def build_session(part, out_dir, sub, stamp, extra):
    """Build the session folder: session_imu/, one roundN_<name>/ capture per round, and session.json.

    Args:
        part: packets (type, seq, t_us, payload) of one recording, in order.
        out_dir: parent folder of the session folder.
        sub: prefix of the session folder name.
        stamp: datetime used in the folder name and passed to capture_lib.build().
        extra: extra_info passed to every capture_lib.build() call.

    Returns:
        (session folder, summary lines, problems, notes).
    """
    upk = _unwrap(part)
    logs = [(i, pk[2], pk[3].decode(errors="replace")) for i, pk in enumerate(upk) if pk[0] == 2]
    sess = os.path.join(out_dir, f"{sub}session_{stamp.strftime('%Y%m%d-%H%M%S')}")
    os.makedirs(sess, exist_ok=True)
    src = "flash dump (firmware v2 session)"

    i_first = next((i for i, _, l in logs if l.startswith(("ARMED", "ROUND", "PRE "))), len(upk))
    preface = [pk for pk in upk[:i_first] if pk[0] == 2]  # REC/SESSION/CFG/IMU started lines

    # Whole-session IMU (taps / sync marks) + all logs
    imu_cap, imu_info = capture_lib.build(
        [pk for pk in upk if pk[0] in (2, 5)],
        out_dir,
        "",
        stamp,
        source=src,
        extra_info=extra,
        cap_dir=os.path.join(sess, "session_imu"),
    )

    rounds, syncs, bursts, errors, pwr = [], [], [], [], {"t_us": [], "vdda_mv": [], "pvd_low": []}
    phases = []  # firmware >= 2.4.0 timed MAIN
    end = None
    # ---- parse the session log lines ----
    for idx, (i, ts, l) in enumerate(logs):
        if m := R_ROUND_START.match(l):
            k = int(m[1])
            j_end = next(
                (jj for jj, _, ll in logs[idx + 1 :] if ll.startswith(("ARMED", "POST ", "SESSION end"))), len(upk)
            )
            rounds.append(
                {
                    "k": k,
                    "name": m[2],
                    "dur_s": int(m[3]),
                    "start_t_us": ts,
                    "end_t_us": None,
                    "end_reason": None,
                    "elapsed_ms": None,
                    "_slice": (i, j_end),
                }
            )
        elif m := R_ROUND_END.match(l):
            r = next((r for r in rounds if r["k"] == int(m[1]) and r["end_t_us"] is None), None)
            if r:
                r.update(end_t_us=ts, end_reason=m[2], elapsed_ms=int(m[3]))
        elif m := R_SYNC.match(l):
            syncs.append({"k": int(m[1]), "virtual": m[2] == "1", "t_us": [_to64(x, ts) for x in m[3].split(",")]})
        elif m := R_BURST.match(l):
            bursts.append(
                {
                    "k": int(m[1]),
                    "n": int(m[2]),
                    "quiet_ms": int(m[3]),
                    "t_us": [_to64(x, ts) for x in m[4].split(",") if x],
                    "peak_mg": [int(x) for x in m[5].split(",") if x],
                    "result": m[6],
                }
            )
        elif m := R_PHASE.match(l):
            phases.append({"name": m[1], "start_t_us": ts, "planned_start_s": int(m[2]), "dur_s": int(m[3])})
        elif m := R_PWR.match(l):
            pwr["t_us"].append(ts)
            pwr["vdda_mv"].append(int(m[1]))
            pwr["pvd_low"].append(int(m[2]))
        elif l.startswith("ERROR"):
            errors.append({"t_us": ts, "line": l})
        elif m := R_END.match(l):
            end = {
                "reason": m[1],
                "rounds_done": int(m[2]),
                "rounds_planned": int(m[3]),
                "sync_marks": int(m[4]),
                "t_us": ts,
            }

    # ---- one capture folder per round ----
    summary, problems, notes = [], [], []
    pt, pv = np.array(pwr["t_us"]), np.array(pwr["vdda_mv"])
    for r in rounds:
        i0, i1 = r.pop("_slice")
        folder = f"round{r['k']}_{r['name']}"
        cap, info = capture_lib.build(
            preface + upk[i0:i1], out_dir, "", stamp, source=src, extra_info=extra, cap_dir=os.path.join(sess, folder)
        )
        r["folder"] = folder
        r["radar_frames"] = info.get("radar", {}).get("frames", 0)
        r["ppg_frames"] = info.get("ppg", {}).get("frames", 0)
        r["imu_samples"] = info.get("imu", {}).get("samples", 0)
        sel = (pt >= r["start_t_us"]) & (pt <= (r["end_t_us"] or pt.max(initial=0))) & (pv > 0) if len(pt) else []
        r["vdda_min_mv"] = int(pv[sel].min()) if len(pt) and sel.any() else None
        gaps = {
            k: info.get(k, {}).get(g, 0)
            for k, g in (("radar", "frame_idx_gaps"), ("ppg", "service_idx_gaps"), ("imu", "idx_gaps"))
        }
        summary.append(
            f"  round {r['k']} {r['name']:8s} -> {folder}: radar {r['radar_frames']}, PPG {r['ppg_frames']}, "
            f"IMU {r['imu_samples']}, ended: {r['end_reason']}, min VDDA {r['vdda_min_mv']} mV"
        )
        if r["end_reason"] != "time":
            problems.append(f"round {r['k']} ended early: {r['end_reason']}")
        for k, g in gaps.items():
            if g:
                problems.append(f"round {r['k']} {k}: {g} gaps")
        if r["vdda_min_mv"] is not None and r["vdda_min_mv"] < VDDA_WARN_MV:
            notes.append(
                f"round {r['k']}: 3V3 rail fell to {r['vdda_min_mv']} mV (battery low) - radar chirp "
                f"bandwidth not guaranteed below 3.3 V VDDLF; check this round's data"
            )
    timed = "mode=timed" in next((l for _, _, l in logs if l.startswith("SESSION started")), "")
    # ---- offline tap gestures in the whole-session IMU (timed mode has no firmware tap detection) ----
    gestures = []
    try:
        t_imu, acc = td.load_board_imu(imu_cap)
        prm = td.TapParams.from_logs([l for _, _, l in logs if l.startswith("CFG tap")])
        main = [(r["start_t_us"], r["end_t_us"] or 1 << 62) for r in rounds]
        ph_map = {"sync_start": "pre", "activity": "main", "sync_end": "post"}
        for b in td.detect(t_imu, acc, prm):
            ph = (
                "main"
                if any(a <= b.t_us[0] <= e for a, e in main)
                else ("pre" if not main or b.t_us[0] < main[0][0] else "post")
            )
            if ph == "main" and phases:  # 2.4.0: sync windows are inside main
                last = [p_ for p_ in phases if p_["start_t_us"] <= b.t_us[0]]
                ph = ph_map.get(last[-1]["name"], "main") if last else "pre"
            gestures.append(
                {
                    "t_us": b.t_us,
                    "peak_mg": [round(x) for x in b.peak_mg],
                    "phase": ph,
                    "accepted": b.accepted,
                    "reason": b.reason,
                }
            )
    except (OSError, KeyError, ValueError):
        pass
    real_syncs = [s for s in syncs if not s["virtual"]]
    if timed:
        # Sync mark per IMU-only minute: any cluster of >= 2 knocks (the firmware does not judge knocks in timed
        # mode, so "exactly 3" is not required); prefer an accepted triple, else the cluster with most knocks
        no_knock = []
        for ph in ("pre", "post"):
            c = [g for g in gestures if g["phase"] == ph and len(g["t_us"]) >= 2]
            if c:
                best = max(c, key=lambda g: (g["accepted"], len(g["t_us"]), max(g["peak_mg"])))
                best["sync_candidate"] = True
            else:
                no_knock.append(ph.upper())
        if phases:
            no_knock = [{"PRE": "SYNC_START", "POST": "SYNC_END"}[x] for x in no_knock]
        if len(no_knock) == 2 and phases:
            notes.append("no knocks in either 30-s sync window: align the H10 with host/sync_motion.py (footsteps)")
        elif len(no_knock) == 2:
            notes.append("no knocks in PRE or POST (expected with sync walks): align the H10 with host/sync_motion.py")
        elif no_knock:
            notes.append(
                f"no knock cluster (>= 2 knocks) found in {no_knock[0]} - sync_h10.py has one mark less "
                "(sync_motion.py needs no knocks)"
            )
        in_main = [g for g in gestures if g["phase"] == "main" and g["accepted"]]
        if in_main and rounds:
            notes.append(
                "triple-knock-like events during the main recording at "
                + ", ".join(f"{(g['t_us'][0] - rounds[0]['start_t_us']) / 1e6:.1f} s" for g in in_main)
                + " after its start - check the radar data there"
            )
    # ---- session-level checks, session.json ----
    planned = end["rounds_planned"] if end else None
    if end is None:
        problems.append("no 'SESSION end' line: power was cut during the session (data up to the cut is kept)")
    elif end["rounds_done"] < end["rounds_planned"]:
        problems.append(f"only {end['rounds_done']} of {end['rounds_planned']} rounds recorded ({end['reason']})")
    if planned and not timed and len(real_syncs) < planned + 1:
        notes.append(f"{len(real_syncs)} tap sync marks (best: {planned + 1}); H10 drift fit needs >= 2")
    if any(s["virtual"] for s in syncs):
        notes.append("virtual (bench) taps present: those are not sync marks")
    for e in errors:
        problems.append(e["line"])

    sj = {
        "clock": "MCU TIM2 1 MHz, unwrapped once per session; same axis as *_timestamps_us.npy in every folder",
        "firmware": next((l for _, _, l in logs if l.startswith("APP ")), ""),
        "session_started": next((l for _, _, l in logs if l.startswith("SESSION started")), ""),
        "end": end,
        "rounds": rounds,
        "sync_marks": syncs,
        "tap_bursts": bursts,
        "errors": errors,
        "pwr": pwr,
        "tap_cfg_log": [l for _, _, l in logs if l.startswith("CFG tap")],
        "mode": "timed" if timed else "taps",
        "offline_tap_gestures": gestures,
        "phases": phases,
        "problems": problems,
        "notes": notes,
    }
    json.dump(sj, open(os.path.join(sess, "session.json"), "w"), indent=2)
    n_marks = sum(1 for g in gestures if g.get("sync_candidate")) if timed else len(real_syncs)
    head = (
        f"{'timed recording' if timed else 'session'}: {os.path.basename(sess)}  rounds "
        f"{end['rounds_done'] if end else '?'}/{planned or '?'}, sync knocks {n_marks}, "
        f"end: {end['reason'] if end else 'none (power cut?)'}"
    )
    return sess, [head] + summary, problems, notes
