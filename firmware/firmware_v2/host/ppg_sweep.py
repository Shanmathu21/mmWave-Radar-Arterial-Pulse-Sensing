"""PPG parameter sweep (docs/ppg_test_plan.md, Phase 1 step 6).

Runs a list of PPG settings one after the other, each as its own board recording, reads them back from the flash,
and scores every run with ppg_quality.py.

  python host/ppg_sweep.py docs/sweeps/p1_exit_check.csv --dry-run     check a plan and show the run order
  python host/ppg_sweep.py docs/sweeps/p1_exit_check.csv               bench (board on USB, no H10)
  python host/ppg_sweep.py docs/sweeps/w1_led.csv --h10 --repeat 2     on the wrist with the Polar H10 (HR error)
  python host/ppg_sweep.py --finish captures/ppgsweep_<...>            read the flash + build again (after a failure)

Needs firmware_v2 >= 2.2.0 (CMD_PPG_CFG, sensor mask in CMD_REC_START). Recordings on people only under the approved
ethics protocol; until then on-body runs are device checks, not study data.

Plan CSV, one run per row ('#' lines are comments):
  name       run label (letters, digits, - and _)
  seconds    recording length (5..3600)
  <field>    any PPG field of fyp_proto.PPG_CFG_FIELDS: fr_clk_div (or fr_div), led_pa, led_rge, adc_rge1, adc_rge2,
             tint, n_exp, dac1, dac2, alc_dis, fdm, led_settle, pd_settle, filt, sinc3, amb. Register codes as in
             firmware src/ppg.h; empty = the firmware default (app_config.h).
  sensors    optional: ppg+imu (default: --sensors), radar+ppg+imu, all, default (= app_config.h set)
  prompt     optional: text shown before the run; the sweep waits for Enter (lights off, strap change, ...)
  note       optional: free text, copied to sweep.json
Order: file order; --repeat N runs the list N times with every second pass reversed (A B C, C B A, ...) so slow
drifts (warm-up, skin temperature, strap settling) do not line up with one setting; --shuffle randomises each pass
instead (seed recorded).

Output: captures/ppgsweep_<label>_<time>/
  sweep.json        plan, run order, settings, the board's lines for every run, problems
  runNN_<name>/     a normal capture folder (Max86174_00 with ppg_status.npy, Bmi270_00, ...; PolarH10/ with --h10)
  ppg_quality.csv   one row per run: ppg_quality.py metrics + every setting
  timing/           clock pings + board log;  PolarH10/raw/  the whole H10 session (--h10)
"""

import argparse
import asyncio
import contextlib
import csv
import datetime
import json
import os
import random
import re
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import capture_lib  # noqa: E402
import fw2  # noqa: E402
import fyp_proto as fp  # noqa: E402
import h10_logger as hl  # noqa: E402
import pc_sync_record as ps  # noqa: E402
import ppg_quality as pq  # noqa: E402

OUT = ps.OUT
MIN_FW = (2, 2, 0)  # CMD_PPG_CFG version 2 + sensor mask in CMD_REC_START
SENSOR_BITS = fp.REC_SENSORS
EXTRA_COLS = ("name", "seconds", "sensors", "prompt", "note")
PER_PING = ("STATUS", "FLASH data:", "REC state=")  # lines the clock pings produce every 0.5 s


# ------------------------------------------------------------------------------------------------ plan


def sensors_text(mask):
    """Return a REC_* sensor mask as text ("ppg+imu"), or "app_config" for 0 (the firmware's default set)."""
    return "+".join(k for k, b in SENSOR_BITS.items() if mask & b) if mask else "app_config"


def load_plan(path, default_sensors):
    """Read and check a plan CSV (format in the module docstring).

    Args:
        path: plan CSV file.
        default_sensors: sensor text for rows without a sensors value.

    Returns:
        List of run dicts (row, name, seconds, cfg = full PPG register-code dict, sensors = REC_* mask, prompt, note).

    Raises:
        SystemExit: on an unknown column, an invalid row or an empty plan.
    """
    with open(path, newline="", encoding="utf-8-sig") as f:
        lines = [l for l in f if l.strip() and not l.lstrip().startswith("#")]
    rd = csv.DictReader(lines)
    known = set(fp.PPG_CFG_DEFAULTS) | set(fp.PPG_CFG_ALIASES)
    for col in rd.fieldnames or []:
        if col.strip() not in known and col.strip() not in EXTRA_COLS:
            raise SystemExit(f"{path}: unknown column {col.strip()!r} (PPG fields: {', '.join(fp.PPG_CFG_DEFAULTS)})")
    plan = []
    for i, r in enumerate(rd, 1):
        r = {k.strip(): (v or "").strip() for k, v in r.items() if k}
        name = r.get("name", "")
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise SystemExit(f"{path} row {i}: name {name!r} - use letters, digits, - and _")
        try:
            secs = int(r.get("seconds", ""))
        except ValueError:
            raise SystemExit(f"{path} row {i} ({name}): seconds missing or not a number")
        if not 5 <= secs <= 3600:
            raise SystemExit(f"{path} row {i} ({name}): seconds {secs} outside 5..3600")
        try:
            cfg = fp.ppg_cfg_v2(**{k: v for k, v in r.items() if k in known and v != ""})
            mask = fp.rec_sensor_mask(r.get("sensors") or default_sensors)
        except ValueError as e:
            raise SystemExit(f"{path} row {i} ({name}): {e}")
        plan.append(
            dict(
                row=i,
                name=name,
                seconds=secs,
                cfg=cfg,
                sensors=mask,
                prompt=r.get("prompt", ""),
                note=r.get("note", ""),
            )
        )
    if not plan:
        raise SystemExit(f"{path}: no runs")
    return plan


def run_order(plan, repeat, shuffle, seed):
    """Return the run order as (pass number, plan index) pairs.

    Each of the `repeat` passes is in file order with every second pass reversed, or shuffled with
    random.Random(seed) when shuffle is set.
    """
    rng = random.Random(seed)
    order = []
    for p in range(repeat):
        idx = list(range(len(plan)))
        if shuffle:
            rng.shuffle(idx)
        elif p % 2:
            idx.reverse()
        order += [(p + 1, i) for i in idx]
    return order


def cfg_diff(cfg):
    """Return the PPG fields that differ from the firmware defaults as "k=v ...", or "defaults"."""
    return " ".join(f"{k}={v}" for k, v in cfg.items() if fp.PPG_CFG_DEFAULTS[k] != v) or "defaults"


def show_plan(plan, order):
    """Print the number of runs, the total recording time and one line per run."""
    print(
        f"{len(order)} runs, {sum(plan[i]['seconds'] for _, i in order) / 60:.1f} min of recording "
        f"(+ ~10 s per run for setup and flushing, + the flash read at the end)"
    )
    for k, (rep, i) in enumerate(order, 1):
        p = plan[i]
        print(
            f"  run{k:02d} pass {rep}  {p['name']:16s} {p['seconds']:4d} s  {sensors_text(p['sensors']):14s} "
            f"{cfg_diff(p['cfg'])}" + (f"   [prompt: {p['prompt']}]" if p["prompt"] else "")
        )


# ------------------------------------------------------------------------------------------------ H10


async def open_h10(a, out, stack):
    """Connect the H10 and stream ECG + ACC + HR into out/PolarH10/raw for the whole sweep (as pc_sync_record.py).

    The files, the stream stop and the disconnect are registered on the AsyncExitStack `stack`.

    Returns:
        State dict: "hr" (last heart rate), "ecg" / "acc" (the MemStreams), "client" (the BleakClient).
    """
    raw = os.path.join(out, "PolarH10", "raw")
    os.makedirs(raw, exist_ok=True)
    ecg = ps.MemStream(os.path.join(raw, "H10_ECG.txt"), "Phone timestamp;sensor timestamp [ns];ecg [uV]", hl.ECG_FS)
    acc = ps.MemStream(
        os.path.join(raw, "H10_ACC.txt"), "Phone timestamp;sensor timestamp [ns];X [mg];Y [mg];Z [mg]", hl.ACC_FS
    )
    files = {hl.ECG: ecg, hl.ACC: acc}
    frames = open(os.path.join(raw, "h10_frames.csv"), "w", newline="")
    frames.write("pc_ns;type;sensor_ts_ns;n\n")
    hrf = open(os.path.join(raw, "h10_hr.csv"), "w", newline="")
    hrf.write("pc_ns;hr_bpm;rr_ms\n")
    stack.callback(lambda: [f.close() for f in (frames, hrf, ecg, acc)])
    st = {"hr": None, "ecg": ecg, "acc": acc}

    def on_pmd(_, d):
        """PMD notification: log the frame's PC arrival time and append the samples to its stream file."""
        t = time.perf_counter_ns()
        mtype, ts, samples = hl.parse_pmd(bytes(d))
        if mtype in files:
            frames.write(f"{t};{mtype};{ts};{len(samples)}\n")
            files[mtype].write(hl.now_str(), ts, samples)

    def on_hr(_, d):
        """HR notification: write one line per RR interval with the PC arrival time."""
        t = time.perf_counter_ns()
        hr, rr = hl.parse_hr(bytes(d))
        st["hr"] = hr
        for r in rr or [None]:
            hrf.write(f"{t};{hr};{'' if r is None else f'{r:.2f}'}\n")

    target = await hl.find(a.name, a.scan_time)
    cl = await stack.enter_async_context(hl.h10_connection(target, True, lambda _: None, a.scan_time))
    await ps._h10_streams(cl, on_pmd, on_hr, ecg, acc)

    async def stop_streams():
        """Send the PMD stop command for ECG and ACC, ignoring errors."""
        for m in (hl.ECG, hl.ACC):
            with contextlib.suppress(Exception):
                await cl.write_gatt_char(hl.PMD_CP, bytes([0x03, m]), response=True)

    stack.push_async_callback(stop_streams)  # runs before the disconnect (exit stack is LIFO)
    st["client"] = cl
    print(f"H10 streaming (ECG {ecg.n}, ACC {acc.n} samples)", flush=True)
    return st


# ------------------------------------------------------------------------------------------------ recording


async def ask(prompt):
    """Ask on the console without blocking the event loop; return the stripped, lower-case answer."""
    return (await asyncio.to_thread(input, prompt)).strip().lower()


async def one_run(a, board, h10, k, rep, p, folder):
    """Configure the PPG settings and record one run.

    Sends CMD_PPG_CFG and checks the board's echo, starts the recording with the run's length and sensor mask, and
    waits for "REC stopped" (sending CMD_REC_STOP if it does not come within the length + 30 s).

    Args:
        a: parsed command-line arguments.
        board: running pc_sync_record.Board.
        h10: open_h10() state dict, or None.
        k: run number.
        rep: pass number.
        p: plan entry (see load_plan).
        folder: runNN_<name> folder name.

    Returns:
        The run record (dict) for sweep.json; status is "failed", "refused", "recorded" or "recorded with problems".

    Raises:
        SystemExit: if the USB link is lost or the board never reports "REC stopped".
    """
    r = dict(
        k=k,
        rep=rep,
        plan_row=p["row"],
        name=p["name"],
        folder=folder,
        seconds=p["seconds"],
        sensors=sensors_text(p["sensors"]),
        cfg=p["cfg"],
        prompt=p["prompt"],
        note=p["note"],
        status="failed",
        problems=[],
        rec_started="",
        board_us_start=None,
        pc_ns_start=None,
        ppg_started="",
        lines=[],
    )
    n0 = len(board.lines)
    board.cmd(fp.make_cmd(fp.CMD_PPG_CFG, fp.ppg_cfg_v2_payload(**p["cfg"])))
    line = await board.await_line(("PPG cfg set", "PPG cfg refused"), 3, n0)
    if not line or line.startswith("PPG cfg refused"):
        r["problems"].append(f"PPG settings not accepted: {line or board.error or 'no answer'}")
        return r
    echo = {fp.PPG_CFG_ALIASES.get(key, key): int(v) for key, v in re.findall(r"(\w+)=(\d+)", line)}
    bad = {key: (v, echo.get(key)) for key, v in p["cfg"].items() if echo.get(key) != v}
    if bad:
        r["problems"].append(f"board echoed other settings {bad}: {line}")
        return r
    n1 = len(board.lines)
    board.cmd(fp.make_cmd(fp.CMD_REC_START, struct.pack("<II", p["seconds"], p["sensors"])))
    line = await board.await_line(("REC duration", "REC refused"), 10, n1)
    if not line or line.startswith("REC refused"):
        r["problems"].append(f"recording not started: {line or board.error or 'no answer'}")
        r["status"] = "refused"
        return r
    st = next(((pc, us, l) for pc, us, l in board.lines[n1:] if l.startswith("REC started")), None)
    if st:
        r["pc_ns_start"], r["board_us_start"], r["rec_started"] = st
    print(f"  {r['rec_started']}", flush=True)
    t0, c0, nxt, stopped = time.monotonic(), dict(board.counts), 10, False
    while time.monotonic() - t0 < p["seconds"] + 30:
        if board.error:
            raise SystemExit(
                f"USB connection to the board lost: {board.error} - the flash keeps what was recorded; "
                f"run --finish on the sweep folder"
            )
        if await board.await_line("REC stopped", 0.2, n1):
            stopped = True
            break
        el = time.monotonic() - t0
        if el >= nxt:
            c = {t: board.counts[t] - c0[t] for t in c0}
            hr = f" | H10 HR {h10['hr']}" if h10 else ""
            print(f"    {el:4.0f}/{p['seconds']} s | live PPG {c[4]} IMU {c[5]} radar {c[3]} pkts{hr}", flush=True)
            nxt += 10
    if not stopped:
        board.cmd(fp.make_cmd(fp.CMD_REC_STOP))
        if not await board.await_line("REC stopped", 15, n1):
            raise SystemExit("the board never reported 'REC stopped' - check it with fw2.py status, then --finish")
        r["problems"].append("recording did not end by itself; stopped by command")
    r["lines"] = [l for _, _, l in board.lines[n1:] if not l.startswith(PER_PING)]
    r["ppg_started"] = next((l for l in r["lines"] if l.startswith("PPG started")), "")
    r["problems"] += [
        l for l in r["lines"] if l.startswith(("PPG config problem", "PPG config refused")) or "failed to start" in l
    ]
    r["status"] = "recorded" if not r["problems"] else "recorded with problems"
    return r


async def record(a, plan, order, out, meta):
    """Check the board, optionally connect the H10, and record every run of the order.

    The board must answer STATUS in PC mode with no session running and report firmware_v2 >= MIN_FW. sweep.json is
    rewritten after every run; timing/board_pings.csv and board_log.csv are written at the end.

    Returns:
        The (stopped) pc_sync_record.Board; its serial port is still open.
    """
    os.makedirs(os.path.join(out, "timing"), exist_ok=True)
    board = ps.Board()
    board.start()
    if await board.await_line("STATUS mode=", 3) is None:
        board.stop()
        raise SystemExit(f"board does not answer STATUS ({board.error or 'timeout'})")
    st0 = next(l for _, _, l in reversed(board.lines) if l.startswith("STATUS mode="))
    n0 = len(board.lines)
    board.cmd(fp.make_cmd(fp.CMD_INFO))
    app = await board.await_line("APP ", 3, n0) or ""
    ver = re.search(r"firmware_v2 (\d+)\.(\d+)\.(\d+)", app)
    if "mode=pc" not in st0 or "session=off" not in st0 or not ver or tuple(map(int, ver.groups())) < MIN_FW:
        board.stop()
        raise SystemExit(
            f"need an idle board in PC mode with firmware_v2 >= {'.'.join(map(str, MIN_FW))} "
            f"(board: {app or 'no APP line'} | {st0}) - flash the new firmware first"
        )
    meta["firmware"] = app
    print(f"board: {app}", flush=True)
    runs = meta["runs"]
    try:
        async with contextlib.AsyncExitStack() as stack:
            h10 = await open_h10(a, out, stack) if a.h10 else None
            if not a.no_wait:
                if await ask("Enter = start the sweep, q = quit: ") == "q":
                    return board
            for k, (rep, i) in enumerate(order, 1):
                p = plan[i]
                folder = f"run{k:02d}_{p['name']}"
                print(
                    f"\n=== run {k}/{len(order)} (pass {rep}) {p['name']}: {p['seconds']} s, "
                    f"{sensors_text(p['sensors'])}, {cfg_diff(p['cfg'])}",
                    flush=True,
                )
                if p["prompt"] or a.prompt:
                    ans = await ask(f"  {p['prompt'] or 'ready?'}  [Enter = run, s = skip, q = end the sweep] ")
                    if ans == "q":
                        break
                    if ans == "s":
                        runs.append(dict(k=k, rep=rep, name=p["name"], folder=folder, status="skipped", cfg=p["cfg"]))
                        continue
                elif k > 1 and a.gap:
                    await asyncio.sleep(a.gap)
                if h10 and not h10["client"].is_connected:
                    raise SystemExit("H10 disconnected - the runs so far are on the flash: run --finish on the folder")
                r = await one_run(a, board, h10, k, rep, p, folder)
                runs.append(r)
                json.dump(meta, open(os.path.join(out, "sweep.json"), "w"), indent=1)
                print(f"  -> {r['status']}" + "".join(f"\n     ! {x}" for x in r["problems"]), flush=True)
                if r["status"] == "refused" and "flash" in " ".join(r["problems"]):
                    print("flash full - ending the sweep here", flush=True)
                    break
    finally:
        board.stop()
        with open(os.path.join(out, "timing", "board_pings.csv"), "w", newline="") as f:
            f.write("t_send_ns;t_recv_ns;board_us\n")
            for q in board.pings:
                f.write(f"{q[0]};{q[1]};{q[2]}\n")
        with open(os.path.join(out, "timing", "board_log.csv"), "w", newline="", encoding="utf-8") as f:
            f.write("pc_ns;board_us;line\n")
            for t, us, line in board.lines:
                f.write(f"{t};{us};{line.replace(';', ',')}\n")
        json.dump(meta, open(os.path.join(out, "sweep.json"), "w"), indent=1)
    return board


# ------------------------------------------------------------------------------------------------ read back + score


def finish(out, ser=None, raw=None):
    """Read the flash (or a saved dump), build runNN_* folders, align the H10, write ppg_quality.csv.

    Args:
        out: sweep folder (with sweep.json).
        ser: open serial port of the board; opened here when None and raw is not given.
        raw: saved flash dump to use instead of reading the board.
    """
    meta = json.load(open(os.path.join(out, "sweep.json")))
    if raw:
        stream, rep_ = open(raw, "rb").read(), {"raw_from": raw}
    else:
        if ser is None:
            ser, _ = fw2.open_board()
            time.sleep(0.3)
        p = fp.Parser()
        fw2.pump(ser, p, None, 0.5, show=())
        stream, rep_ = fw2.dump_all(ser, p)
        ser.close()
        raw = os.path.join(OUT, "flash_raw", os.path.basename(out) + ".bin")
        os.makedirs(os.path.dirname(raw), exist_ok=True)
        open(raw, "wb").write(stream)
        rep_["raw"] = raw
    fparser = fp.Parser()
    pkts = fparser.feed(stream)
    starts = [i for i, pk in enumerate(pkts) if pk[0] == 2 and pk[3].startswith(b"REC started")]
    stamp = datetime.datetime.now().astimezone()
    has_h10 = os.path.exists(os.path.join(out, "PolarH10", "raw", "h10_frames.csv"))
    rows = []
    for r in meta["runs"]:
        if not r.get("rec_started"):
            continue
        key = (r["rec_started"].split(" at ")[0] + " at ").encode()  # "REC started #k at "
        hit = [i for i in starts if pkts[i][3].startswith(key)]
        if not hit:
            r.setdefault("problems", []).append("recording not found in the flash data")
            print(f"{r['folder']}: not found in the flash data")
            continue
        i0 = hit[-1]
        i1 = next((i for i in starts if i > i0), len(pkts))
        cap = os.path.join(out, r["folder"])
        info_run = {
            k: r.get(k)
            for k in (
                "k",
                "rep",
                "plan_row",
                "name",
                "seconds",
                "sensors",
                "cfg",
                "prompt",
                "note",
                "status",
                "problems",
            )
        }
        _, info = capture_lib.build(
            pkts[i0:i1],
            OUT,
            "",
            stamp,
            source="flash dump (firmware v2), ppg_sweep.py",
            extra_info={
                "sweep_run": info_run,
                "sweep": os.path.basename(out),
                "flash_dump": dict(rep_, stream_crc_errors=fparser.crc_errors),
            },
            cap_dir=cap,
        )
        d = info.get("ppg", {})
        r["ppg_frames"] = d.get("frames")
        print(
            f"{r['folder']}: PPG {d.get('frames', 0)} frames, gaps {d.get('service_idx_gaps')}, exp_ovf "
            f"{d.get('exp_ovf')}, led_compb {d.get('led1_compb')}, bad tags {d.get('bad_tags')}",
            flush=True,
        )
        if has_h10 and r.get("board_us_start") is not None:
            try:
                ps.analyse(cap, src=out, board_us_start=r["board_us_start"])
            except (Exception, SystemExit) as e:
                r.setdefault("problems", []).append(f"H10 alignment failed: {e!r}")
                print(f"  H10 alignment failed: {e!r}")
        pdir = os.path.join(cap, "Max86174_00")
        q = pq.analyse(pdir) if os.path.isdir(pdir) else None
        if q:
            q.update(run=r["folder"], name=r["name"], rep=r.get("rep"))
            rows.append(q)
    json.dump(meta, open(os.path.join(out, "sweep.json"), "w"), indent=1)
    if rows:
        cols = ["run", "name", "rep"] + [c for c in pq.COLS if c != "recording"]
        if any(pq.AMB_COLS[0] in q for q in rows):
            cols = cols[:-1] + pq.AMB_COLS + cols[-1:]
        with open(os.path.join(out, "ppg_quality.csv"), "w") as fh:
            fh.write(",".join(cols + pq.SET_COLS) + "\n")
            for q in rows:
                fh.write(",".join(pq.fmt(q.get(c, "")) for c in cols + pq.SET_COLS) + "\n")
        short = [
            "run",
            "rep",
            "pd1_dc%fs",
            "pd2_dc%fs",
            "pd1_noise_ppm",
            "pd2_noise_ppm",
            "pd1_snr_db",
            "pd2_snr_db",
            "pd1_sqi",
            "pd2_sqi",
            "cm_corr",
            "pd1_hr_err",
            "pd2_hr_err",
            "exp_ovf",
            "led_compb",
            "cfg",
        ]
        print("\n" + "\t".join(short))
        for q in rows:
            print("\t".join(pq.fmt(q.get(c, "")) for c in short))
        print(f"\nper-run metrics + settings: {os.path.join(out, 'ppg_quality.csv')}")
    else:
        print("no run produced PPG data long enough to score (>= ~10 s)")


def main():
    """Parse the command line, then check the plan (--dry-run), run the sweep, or --finish an earlier one."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("plan", nargs="?", help="plan CSV (see above)")
    ap.add_argument("--repeat", type=int, default=1, help="passes through the plan (default 1)")
    ap.add_argument("--shuffle", action="store_true", help="random order in every pass (instead of A B C / C B A)")
    ap.add_argument("--seed", type=int, help="random seed for --shuffle (default: time)")
    ap.add_argument(
        "--sensors",
        default="ppg+imu",
        help="board sensors for rows without a sensors column (default ppg+imu: IMU for the still-window gate)",
    )
    ap.add_argument("--prompt", action="store_true", help="wait for Enter before every run")
    ap.add_argument("--no-wait", action="store_true", help="start the first run without asking")
    ap.add_argument("--gap", type=float, default=3.0, help="seconds between runs without a prompt (default 3)")
    ap.add_argument("--h10", action="store_true", help="record the Polar H10 over the whole sweep (HR reference)")
    ap.add_argument("--name", default="Polar H10", help="part of the H10's Bluetooth name")
    ap.add_argument("--scan-time", type=float, default=25)
    ap.add_argument("--label", help="folder label (default: the plan file name)")
    ap.add_argument("--dry-run", action="store_true", help="check the plan and print the run order; no board")
    ap.add_argument("--finish", metavar="FOLDER", help="read the flash (or --raw) and build + score an earlier sweep")
    ap.add_argument("--raw", metavar="BIN", help="--finish: use this saved flash dump instead of reading the board")
    a = ap.parse_args()
    if a.finish:
        finish(os.path.abspath(a.finish), raw=a.raw)
        return
    if not a.plan:
        ap.error("plan CSV needed (or --finish FOLDER)")
    if a.repeat < 1:
        ap.error("--repeat must be >= 1")
    seed = a.seed if a.seed is not None else int(time.time())
    plan = load_plan(a.plan, a.sensors)
    order = run_order(plan, a.repeat, a.shuffle, seed)
    show_plan(plan, order)
    if a.dry_run:
        return
    label = a.label or os.path.splitext(os.path.basename(a.plan))[0]
    out = os.path.join(OUT, f"ppgsweep_{re.sub(r'[^A-Za-z0-9_-]', '_', label)}_{time.strftime('%Y%m%d-%H%M%S')}")
    os.makedirs(out, exist_ok=True)
    meta = {
        "plan_file": os.path.abspath(a.plan),
        "plan_csv": open(a.plan, encoding="utf-8-sig").read(),
        "args": vars(a),
        "seed": seed if a.shuffle else None,
        "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "order": [
            {"k": k, "rep": rep, "plan_row": plan[i]["row"], "name": plan[i]["name"]}
            for k, (rep, i) in enumerate(order, 1)
        ],
        "runs": [],
    }
    print(f"sweep folder: {out}", flush=True)
    board = asyncio.run(record(a, plan, order, out, meta))
    if not any(r.get("rec_started") for r in meta["runs"]):
        board.s.close()
        print("nothing was recorded")
        return
    print("\nreading the board's flash ...", flush=True)
    finish(out, ser=board.s)


if __name__ == "__main__":
    main()
