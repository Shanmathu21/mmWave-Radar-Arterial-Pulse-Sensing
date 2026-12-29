"""Firmware v2 control: record radar + PPG + IMU to the board's flash and read it back over USB.

  python host/fw2.py collect               read all recordings, verify, save, then ASK before erasing the flash
  python host/fw2.py dump [--name rec_]    read all recordings back and build the capture folders (no erase)
  python host/fw2.py status                mode, session state, recording counters, supply voltage
  python host/fw2.py info                  firmware version + compiled-in settings (CFG lines)
  python host/fw2.py start [--seconds 60]  PC recording (default 30 s; Ctrl+C = stop early; the data so far is kept)
                       [--sensors ppg+imu]  only these sensors (radar, ppg, imu; firmware_v2 >= 2.2.0)
  python host/fw2.py ppgcfg led_pa=64 tint=2   PPG settings for the next recordings (firmware_v2 >= 2.2.0): the
                                           named fields, every other field = the app_config.h default (fyp_proto
                                           PPG_CFG_FIELDS); ppgcfg --defaults = back to app_config.h. Kept until
                                           the board resets. Several settings in a row: host/ppg_sweep.py
  python host/fw2.py stop                  end a PC recording / close a running session
  python host/fw2.py session               bench test of the battery recording over USB, every step shown live
                                           (timed mode: --pre 10 --rec 60 --post 10 for a short test; tap
                                           session mode: tap the board 3x per round, or type t + Enter)
  python host/fw2.py tap                   one virtual tap gesture for a session waiting for taps

Battery (no PC at power-up), default timed mode (firmware 2.4.0): 2 min nothing recorded -> one radar + PPG + IMU
recording of 30 s sync (knocks) + 8 min activity + 30 s sync (knocks) -> board off; the H10 is aligned from the
knocks (sync_h10.py) or the footsteps (sync_motion.py). One session needs an EMPTY flash: collect after each.
See README.md and docs/field_protocol.md for the procedure, the LED patterns and what to do on errors.

Output: captures/<name><YYYYMMDD-HHMMSS>/  (RadarIfxAvian_00, Max86174_00, Bmi270_00, fyp_capture_info.json)
for a PC recording, and for a session:
  captures/<name>NN_session_<YYYYMMDD-HHMMSS>/
    session.json      rounds, sync marks (tap times), tap decisions, supply log, errors - all on the MCU clock
    session_imu/      IMU for the whole session (taps / sync marks) + every firmware log line
    round1_static/    radar + PPG + IMU of round 1 (same layout as a PC recording -> pulse pipeline unchanged)
    round2_walk/ ...
plus the raw flash byte stream in captures/flash_raw/. Settings are changed in src/app_config.h (rebuild + flash).
"""

import argparse
import datetime
import hashlib
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import capture_lib  # noqa: E402
import session_lib  # noqa: E402
import fyp_proto as fp  # noqa: E402

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "captures"))  # firmware_v2/captures/


def open_board():
    """Open the board's CDC port and a fresh packet parser; exit with a message if no board is found.

    Returns:
        (serial port, fyp_proto.Parser).
    """
    port, _ = fp.find_port()
    if not port:
        sys.exit("board not found (USB 0483:5740) - is firmware v2 running and USB-C connected?")
    s = fp.open_port(port)
    return s, fp.Parser()


def pump(
    s,
    p,
    until,
    timeout,
    show=(
        "CMD",
        "REC",
        "STATUS",
        "INFO",
        "CFG",
        "APP",
        "FLASH",
        "DUMP",
        "RADAR config",
        "RADAR started",
        "PPG started",
        "IMU started",
    ),
):
    """Read packets for up to `timeout` seconds and print log lines that start with one of `show`.

    Args:
        s: open serial port.
        p: fyp_proto.Parser.
        until: prefix (str or tuple of str) of the log line to wait for; None = just read until the timeout.
        timeout: maximum time in seconds.
        show: prefixes of the log lines to print.

    Returns:
        The first log line starting with `until`, or None on timeout.
    """
    t_end = time.time() + timeout
    while time.time() < t_end:
        for typ, seq, ts, pl in p.feed(s.read(1 << 20)):
            if typ == 2:
                line = pl.decode(errors="replace")
                if line.startswith(show):
                    print("  " + line, flush=True)
                if until and line.startswith(until):
                    return line
    return None


def dump_range(s, p, start, max_pages, quiet=False):
    """Request flash pages [start, start+max_pages) (max_pages 0 = to the end) and collect the PKT_FLASH replies.

    Waits up to 30 min for the "DUMP done" line.

    Returns:
        ({page: data}, ecc_flag_pages, done_log, order): done_log is the "DUMP done" line, or None if the dump was
        refused or timed out; order lists (packet seq, page) in arrival order.
    """
    s.write(fp.make_cmd(fp.CMD_FLASH_DUMP, struct.pack("<II", max_pages, start)))
    got, ecc_flags, done, t0 = {}, 0, None, time.time()
    order = []  # (seq, page) in arrival order
    t_end = time.time() + 1800
    while done is None and time.time() < t_end:
        for typ, seq, ts, pl in p.feed(s.read(1 << 20)):
            if typ == 6:
                h = fp.FLASH_HDR.unpack_from(pl)
                got[h[0]] = bytes(pl[fp.FLASH_HDR.size : fp.FLASH_HDR.size + h[3]])
                order.append((seq, h[0]))
                ecc_flags += ((h[1] >> 4) & 3) != 0
                if not quiet and len(got) % 2000 == 0:
                    print(
                        f"  {len(got)} pages ({len(got) * 2 / 1024:.1f} MB) "
                        f"{len(got) * 2048 / (time.time() - t0) / 1e3:.0f} kB/s",
                        flush=True,
                    )
            elif typ == 2:
                line = pl.decode(errors="replace")
                if line.startswith("DUMP refused"):
                    print("  " + line)
                    return got, ecc_flags, None, order
                if line.startswith("DUMP done"):
                    done = line
    return got, ecc_flags, done, order


def _kv(line):
    """Return the key=<digits> tokens of a log line as a dict of ints."""
    return {k: int(v) for k, v in (x.split("=") for x in line.split() if "=" in x and x.split("=")[1].isdigit())}


def dump_all(s, p):
    """Read every stored flash page; pages lost on USB are re-requested. Exits if the dump does not complete.

    Returns:
        (stream bytes, report dict): the pages concatenated in page order, and the page / ECC counters.
    """
    print("reading the flash ...", flush=True)
    t0 = time.time()
    pages, ecc_flags, done, order = dump_range(s, p, 0, 0)
    if done is None:
        sys.exit("dump did not complete")
    kv = _kv(done)
    n_dev = kv["pages"]
    retried = 0
    # The board skips bad blocks and erased tail pages, so page numbers have legal holes: use the packet sequence
    # number (consecutive for every page the board sent) to find what the USB link lost.
    order.sort()
    missing = [
        (order[i][1] + 1, order[i + 1][0] - order[i][0] - 1)
        for i in range(len(order) - 1)
        if order[i + 1][0] - order[i][0] > 1
    ]
    if order and len(pages) + sum(n for _, n in missing) < n_dev:
        missing.append((order[-1][1] + 1, n_dev - len(pages) - sum(n for _, n in missing)))
    if not order and n_dev:
        missing.append((0, n_dev))
    for start, n in missing:
        more, e2, _, _ = dump_range(s, p, start, n, quiet=True)
        pages.update(more)
        ecc_flags += e2
        retried += len(more)
    stream = b"".join(pages[k] for k in sorted(pages))
    rep_ = {
        "pages": len(pages),
        "device_pages": n_dev,
        "refetched": retried,
        "bytes": len(stream),
        "end_block": kv.get("end_block"),
        "recordings_on_flash": kv.get("recordings"),
        "ecc_corrected": kv.get("ecc_corrected"),
        "ecc_uncorrectable": kv.get("ecc_uncorrectable"),
        "ecc_flag_pages": ecc_flags,
        "dump_log": done,
    }
    print(
        f"  {len(pages)} pages (board: {n_dev}), re-fetched {retried}, {len(stream) / 1e6:.1f} MB in "
        f"{time.time() - t0:.1f} s; ECC corrected {kv.get('ecc_corrected')}, uncorrectable {kv.get('ecc_uncorrectable')}"
    )
    return stream, rep_


def build_all(stream, rep_, name):
    """Save the raw stream, split it at each "REC started" line and build one capture folder per recording.

    Session recordings go through session_lib.build_session(), the others through capture_lib.build().

    Returns:
        (caps, problems): the capture / session folders and a list of failed-check messages.
    """
    stamp = datetime.datetime.now().astimezone()
    raw_dir = os.path.join(OUT, "flash_raw")
    os.makedirs(raw_dir, exist_ok=True)
    raw_path = os.path.join(raw_dir, f"{name}{stamp.strftime('%Y%m%d-%H%M%S')}.bin")
    open(raw_path, "wb").write(stream)
    raw_ok = hashlib.sha256(open(raw_path, "rb").read()).digest() == hashlib.sha256(stream).digest()
    fparser = fp.Parser()
    pkts = fparser.feed(stream)
    starts = [i for i, pk in enumerate(pkts) if pk[0] == 2 and pk[3].startswith(b"REC started")]
    caps, problems = [], []
    for j, i0 in enumerate(starts):
        part = pkts[i0 : starts[j + 1] if j + 1 < len(starts) else len(pkts)]
        sub = f"{name}{j + 1:02d}_"
        extra = {
            "flash_dump": dict(
                rep_,
                raw=raw_path,
                recording_index=j + 1,
                recordings_in_dump=len(starts),
                stream_crc_errors=fparser.crc_errors,
            )
        }
        if session_lib.is_session(part):
            sess, lines, probs, notes = session_lib.build_session(part, OUT, sub, stamp, extra)
            caps.append(sess)
            print(f"recording {j + 1}: " + "\n".join(lines))
            for n_ in notes:
                print("  note: " + n_)
            problems += [f"recording {j + 1}: {x}" for x in probs]
            continue
        cap, info = capture_lib.build(part, OUT, sub, stamp, source="flash dump (firmware v2)", extra_info=extra)
        caps.append(cap)
        logs = info.get("firmware_logs", [])
        head = next((l for l in logs if l.startswith("REC started")), "")
        why = next(
            (l for l in logs if l.startswith(("REC stopping", "REC recorder ended"))), "(no stop line: power cut?)"
        )
        print(f"recording {j + 1}: {os.path.basename(cap)}\n  {head}\n  {why}")
        for k in ("radar", "ppg", "imu"):
            d = info.get(k)
            if not d:
                print(f"  {k:5s} -")
                continue
            n = d.get("frames", d.get("samples"))
            gaps = d.get("frame_idx_gaps", d.get("service_idx_gaps", d.get("idx_gaps", 0)))
            print(
                f"  {k:5s} {n:6d}  gaps {gaps}"
                + (f"  rate {d['rate_hz']:.2f} Hz" if "rate_hz" in d else "")
                + (f"  fifo_err {d['fifo_errors']}" if "fifo_errors" in d else "")
            )
            if gaps:
                problems.append(f"recording {j + 1} {k}: {gaps} gaps")
    if not starts:
        problems.append("no recording found in the flash data")
    if rep_["pages"] != rep_["device_pages"]:
        problems.append(f"pages read {rep_['pages']} != board {rep_['device_pages']}")
    if rep_.get("ecc_uncorrectable"):
        problems.append(f"{rep_['ecc_uncorrectable']} pages with uncorrectable ECC errors")
    if fparser.crc_errors:
        problems.append(f"{fparser.crc_errors} packets with CRC errors")
    if not raw_ok:
        problems.append("raw file re-read mismatch")
    print(f"raw flash data: {raw_path}" + ("" if raw_ok else "  (RE-READ MISMATCH)"))
    return caps, problems


def main():
    """Parse the command line and run one fw2 command (see the module docstring)."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    st = sub.add_parser("start")
    st.add_argument("--seconds", type=int, default=0, help="0 = firmware default (APP_REC_DEFAULT_S)")
    st.add_argument("--no-wait", action="store_true")
    st.add_argument("--no-dump", action="store_true")
    st.add_argument("--name", default="rec_")
    st.add_argument("--sensors", help="e.g. ppg+imu, radar+ppg+imu, all (default: app_config.h set)")
    pc = sub.add_parser("ppgcfg", help="PPG settings for the next recordings")
    pc.add_argument("fields", nargs="*", metavar="field=value")
    pc.add_argument("--defaults", action="store_true", help="back to the app_config.h settings")
    sub.add_parser("stop")
    sub.add_parser("status")
    sub.add_parser("info")
    du = sub.add_parser("dump")
    du.add_argument("--name", default="rec_")
    se = sub.add_parser("session", help="bench test of the battery recording over USB (live view)")
    se.add_argument("--pre", type=int, default=0, help="timed mode: PRE seconds (with --rec)")
    se.add_argument("--rec", type=int, default=0, help="timed mode: main recording seconds (0 = app_config.h times)")
    se.add_argument("--post", type=int, default=0, help="timed mode: POST seconds (with --rec)")
    sub.add_parser("tap", help="virtual tap gesture for a session waiting for taps")
    co = sub.add_parser("collect")
    co.add_argument("--name", default="rec_")
    a = ap.parse_args()
    # Build the command payload before opening the port, so argument errors exit early.
    payload = b""
    if a.cmd == "ppgcfg":
        if a.defaults == bool(a.fields):
            ap.error("ppgcfg: give field=value pairs, or --defaults")
        try:
            kv = dict(f.split("=", 1) for f in a.fields)
            payload = b"" if a.defaults else fp.ppg_cfg_v2_payload(**kv)
        except ValueError as e:
            ap.error(f"ppgcfg: {e}")
    elif a.cmd == "start":
        try:
            mask = fp.rec_sensor_mask(a.sensors)
        except ValueError as e:
            ap.error(f"start --sensors: {e}")
        payload = struct.pack("<II", a.seconds, mask) if mask else struct.pack("<I", a.seconds)

    s, p = open_board()
    time.sleep(0.3)
    pump(s, p, None, 0.3, show=())  # drop the backlog
    if a.cmd == "info":
        s.write(fp.make_cmd(fp.CMD_INFO))
        pump(s, p, "INFO bootloader", 5)
    elif a.cmd == "ppgcfg":
        s.write(fp.make_cmd(fp.CMD_PPG_CFG, payload))
        line = pump(s, p, ("PPG cfg set", "PPG cfg refused", "CMD unknown"), 5, show=("CMD", "PPG cfg"))
        if not line or not line.startswith("PPG cfg set"):
            s.close()
            sys.exit("not set" + (" - firmware_v2 >= 2.2.0 needed" if line and "unknown" in line else ""))
    elif a.cmd == "status":
        s.write(fp.make_cmd(fp.CMD_STATUS))
        pump(s, p, "REC state", 5)
    elif a.cmd == "stop":
        s.write(fp.make_cmd(fp.CMD_REC_STOP))
        pump(s, p, ("REC stopped", "REC not recording", "SESSION closed"), 15)
    elif a.cmd == "tap":
        s.write(fp.make_cmd(fp.CMD_TAP))
        pump(s, p, ("SYNC", "TAP virtual refused"), 5, show=("TAP", "SYNC", "SETTLE", "SESSION"))
    elif a.cmd == "session":
        import threading
        import queue

        print(
            "bench session: tap the board 3x (like on the wrist) to start each round, or type t + Enter for a "
            "virtual tap; Ctrl+C closes the session (data kept). Tap decisions are printed as they happen."
        )
        s.write(fp.make_cmd(fp.CMD_SESSION, struct.pack("<III", a.pre, a.rec, a.post)))
        keys = queue.Queue()
        threading.Thread(target=lambda: [keys.put(line.strip()) for line in sys.stdin], daemon=True).start()
        show = (
            "SESSION",
            "ARMED",
            "TAP",
            "SYNC",
            "SETTLE",
            "ROUND",
            "ERROR",
            "PWR",
            "REC stopped",
            "RADAR started",
            "PRE ",
            "POST ",
            "WAIT ",
            "PHASE ",
            "PPG started",
            "IMU started",
        )
        t_pwr = 0
        try:
            while True:
                for typ, seq, ts, pl in p.feed(s.read(1 << 20)):
                    if typ != 2:
                        continue
                    line = pl.decode(errors="replace")
                    if line.startswith("PWR"):  # one per second: show every 10th
                        t_pwr += 1
                        if t_pwr % 10:
                            continue
                    if line.startswith(show):
                        print(f"  {ts / 1e6:9.3f}  {line}", flush=True)
                    if line.startswith(("SESSION closed", "SESSION error state left", "SESSION refused")):
                        raise StopIteration
                while not keys.empty():
                    if keys.get().lower().startswith("t"):
                        s.write(fp.make_cmd(fp.CMD_TAP))
        except KeyboardInterrupt:
            print("closing the session ...", flush=True)
            s.write(fp.make_cmd(fp.CMD_REC_STOP))
            pump(s, p, "SESSION closed", 15, show=("SESSION", "ROUND", "REC"))
        except StopIteration:
            pass
        print("read it back with: python host/fw2.py dump   (or collect)")
    elif a.cmd in ("dump", "collect"):
        stream, rep_ = dump_all(s, p)
        if not stream:
            print("flash is empty - nothing to read")
        else:
            caps, problems = build_all(stream, rep_, a.name)
            if a.cmd == "collect":
                n, end = len(caps), rep_["end_block"]
                if problems:
                    print("CHECKS FAILED:\n  " + "\n  ".join(problems))
                    ans = input(
                        f"Erase anyway? The {n} recording(s) are saved above. Type ERASE to erase, Enter to keep: "
                    )
                    ok = ans.strip() == "ERASE"
                else:
                    print(f"all checks passed: {n} recording(s) saved, {rep_['pages']} pages, 0 CRC / ECC errors")
                    ans = input(f"Erase these {n} recording(s) from the board's flash (blocks 0..{end - 1})? [y/N] ")
                    ok = ans.strip().lower() in ("y", "yes")
                if ok:
                    s.write(fp.make_cmd(fp.CMD_FLASH_ERASE, struct.pack("<II", fp.CMD_FLASH_ERASE_KEY, end)))
                    line = pump(s, p, ("ERASE done", "ERASE refused"), 60)
                    if line and line.startswith("ERASE done") and line.rstrip().endswith("block 0"):
                        print("flash erased and checked empty")
                    else:
                        print("ERASE did not complete - data is still on the flash")
                else:
                    print("kept on the flash")
    elif a.cmd == "start":
        print("note: starting a recording from the PC appends it to the flash (nothing is overwritten)")
        s.write(fp.make_cmd(fp.CMD_REC_START, payload))
        line = pump(s, p, ("REC duration", "REC refused"), 10)
        if not line or line.startswith("REC refused"):
            s.close()
            sys.exit("recording did not start")
        if a.no_wait:
            print("recording runs on the board; use 'fw2.py stop' / 'fw2.py status' / 'fw2.py dump'")
            s.close()
            sys.exit(0)
        secs = int(line.split("duration ")[1].split()[0])
        print(f"recording {secs} s ... (Ctrl+C = stop early)", flush=True)
        t0, nxt, end = time.time(), 5, None
        try:
            while end is None and time.time() - t0 < secs + 30:
                end = pump(
                    s,
                    p,
                    "REC stopped",
                    0.2,
                    show=(
                        "REC",
                        "RADAR config",
                        "RADAR started",
                        "PPG config",
                        "PPG started",
                        "IMU started",
                        "CMD",
                        "PERF",
                    ),
                )
                if time.time() - t0 >= nxt and end is None:
                    print(f"  {nxt} s", flush=True)
                    nxt += 5
        except KeyboardInterrupt:
            print("stopping ...", flush=True)
            s.write(fp.make_cmd(fp.CMD_REC_STOP))
            end = pump(s, p, "REC stopped", 10)
        if end is None:
            s.close()
            sys.exit("no 'REC stopped' from the board - check 'fw2.py status'")
        if not a.no_dump:
            stream, rep_ = dump_all(s, p)
            caps, problems = build_all(stream, rep_, a.name)
            print("all recordings on the flash were read (use 'collect' to erase them)")
            if problems:
                print("CHECKS FAILED:\n  " + "\n  ".join(problems))
    s.close()


if __name__ == "__main__":
    main()
