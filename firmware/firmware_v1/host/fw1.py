"""Firmware v1 control: record radar + PPG + IMU to the board's flash and read it back over USB.

  python host/fw1.py start                 record APP_REC_DEFAULT_S (30 s), wait, then read back + build files
  python host/fw1.py start --seconds 60    record 60 s (Ctrl+C = stop early; the data recorded so far is kept)
  python host/fw1.py start --no-wait       start and exit (the board keeps recording; use stop / dump later)
  python host/fw1.py stop                  end the recording early
  python host/fw1.py status                idle / recording / flushing + counters
  python host/fw1.py info                  firmware version + compiled-in settings (CFG lines)
  python host/fw1.py dump [--name rec_]    read all recordings back and build the capture folders (no erase)
  python host/fw1.py collect               read all recordings, verify, save, then ASK before erasing the flash

Battery mode (no PC at power-up): 60 s setup (LED blinks) -> 120 s recording (LED steady) -> off (LED off).
Never connect USB and the battery at the same time (the board has no charger / power path).

Output: captures/<name><YYYYMMDD-HHMMSS>/  (RadarIfxAvian_00, Max86174_00, Bmi270_00, fyp_capture_info.json)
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
import fyp_proto as fp  # noqa: E402

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "captures"))


def open_board():
    port, _ = fp.find_port()
    if not port:
        sys.exit("board not found (USB 0483:5740) - is firmware v1 running and USB-C connected?")
    s = fp.open_port(port)
    return s, fp.Parser()


def pump(s, p, until, timeout, show=("CMD", "REC", "STATUS", "INFO", "CFG", "APP", "FLASH", "DUMP", "RADAR config",
                                     "RADAR started", "PPG started", "IMU started")):
    """read packets, print interesting log lines, return the first line starting with `until` (or None)."""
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
    """request pages [start, start+max_pages) (0 = to the end); returns ({page: data}, ecc_flag_pages, done_log)."""
    s.write(fp.make_cmd(fp.CMD_FLASH_DUMP, struct.pack("<II", max_pages, start)))
    got, ecc_flags, done, t0 = {}, 0, None, time.time()
    order = []                                           # (seq, page) in arrival order
    t_end = time.time() + 1800
    while done is None and time.time() < t_end:
        for typ, seq, ts, pl in p.feed(s.read(1 << 20)):
            if typ == 6:
                h = fp.FLASH_HDR.unpack_from(pl)
                got[h[0]] = bytes(pl[fp.FLASH_HDR.size:fp.FLASH_HDR.size + h[3]])
                order.append((seq, h[0]))
                ecc_flags += ((h[1] >> 4) & 3) != 0
                if not quiet and len(got) % 2000 == 0:
                    print(f"  {len(got)} pages ({len(got) * 2 / 1024:.1f} MB) "
                          f"{len(got) * 2048 / (time.time() - t0) / 1e3:.0f} kB/s", flush=True)
            elif typ == 2:
                line = pl.decode(errors="replace")
                if line.startswith("DUMP refused"):
                    print("  " + line)
                    return got, ecc_flags, None, order
                if line.startswith("DUMP done"):
                    done = line
    return got, ecc_flags, done, order


def _kv(line):
    return {k: int(v) for k, v in (x.split("=") for x in line.split() if "=" in x and x.split("=")[1].isdigit())}


def dump_all(s, p):
    """read every stored page; returns (stream bytes, report dict). Pages lost on USB are re-requested."""
    print("reading the flash ...", flush=True)
    t0 = time.time()
    pages, ecc_flags, done, order = dump_range(s, p, 0, 0)
    if done is None:
        sys.exit("dump did not complete")
    kv = _kv(done)
    n_dev = kv["pages"]
    retried = 0
    # the board skips bad blocks and erased tail pages, so page numbers have legal holes: use the packet sequence
    # number (consecutive for every page the board sent) to find what the USB link lost
    order.sort()
    missing = [(order[i][1] + 1, order[i + 1][0] - order[i][0] - 1) for i in range(len(order) - 1)
               if order[i + 1][0] - order[i][0] > 1]
    if order and len(pages) + sum(n for _, n in missing) < n_dev:
        missing.append((order[-1][1] + 1, n_dev - len(pages) - sum(n for _, n in missing)))
    if not order and n_dev:
        missing.append((0, n_dev))
    for start, n in missing:
        more, e2, _, _ = dump_range(s, p, start, n, quiet=True)
        pages.update(more); ecc_flags += e2; retried += len(more)
    stream = b"".join(pages[k] for k in sorted(pages))
    rep_ = {"pages": len(pages), "device_pages": n_dev, "refetched": retried, "bytes": len(stream),
            "end_block": kv.get("end_block"), "recordings_on_flash": kv.get("recordings"),
            "ecc_corrected": kv.get("ecc_corrected"), "ecc_uncorrectable": kv.get("ecc_uncorrectable"),
            "ecc_flag_pages": ecc_flags, "dump_log": done}
    print(f"  {len(pages)} pages (board: {n_dev}), re-fetched {retried}, {len(stream) / 1e6:.1f} MB in "
          f"{time.time() - t0:.1f} s; ECC corrected {kv.get('ecc_corrected')}, uncorrectable {kv.get('ecc_uncorrectable')}")
    return stream, rep_


def build_all(stream, rep_, name):
    """split the stream at each "REC started" line and build one capture folder per recording."""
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
        part = pkts[i0:starts[j + 1] if j + 1 < len(starts) else len(pkts)]
        sub = f"{name}{j + 1:02d}_"
        extra = {"flash_dump": dict(rep_, raw=raw_path, recording_index=j + 1, recordings_in_dump=len(starts),
                                    stream_crc_errors=fparser.crc_errors)}
        cap, info = capture_lib.build(part, OUT, sub, stamp, source="flash dump (firmware v1)", extra_info=extra)
        caps.append(cap)
        logs = info.get("firmware_logs", [])
        head = next((l for l in logs if l.startswith("REC started")), "")
        why = next((l for l in logs if l.startswith(("REC stopping", "REC recorder ended"))), "(no stop line: power cut?)")
        print(f"recording {j + 1}: {os.path.basename(cap)}\n  {head}\n  {why}")
        for k in ("radar", "ppg", "imu"):
            d = info.get(k)
            if not d:
                print(f"  {k:5s} -")
                continue
            n = d.get("frames", d.get("samples"))
            gaps = d.get("frame_idx_gaps", d.get("service_idx_gaps", d.get("idx_gaps", 0)))
            print(f"  {k:5s} {n:6d}  gaps {gaps}" + (f"  rate {d['rate_hz']:.2f} Hz" if "rate_hz" in d else "") +
                  (f"  fifo_err {d['fifo_errors']}" if "fifo_errors" in d else ""))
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


ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
sub = ap.add_subparsers(dest="cmd", required=True)
st = sub.add_parser("start")
st.add_argument("--seconds", type=int, default=0, help="0 = firmware default (APP_REC_DEFAULT_S)")
st.add_argument("--no-wait", action="store_true")
st.add_argument("--no-dump", action="store_true")
st.add_argument("--name", default="rec_")
sub.add_parser("stop")
sub.add_parser("status")
sub.add_parser("info")
du = sub.add_parser("dump")
du.add_argument("--name", default="rec_")
ft = sub.add_parser("fieldtest", help="bench test of battery mode over USB (ends with the board asleep)")
ft.add_argument("--setup", type=int, default=10)
ft.add_argument("--seconds", type=int, default=20)
co = sub.add_parser("collect")
co.add_argument("--name", default="rec_")
a = ap.parse_args()

s, p = open_board()
time.sleep(0.3)
pump(s, p, None, 0.3, show=())                                # drop the backlog
if a.cmd == "info":
    s.write(fp.make_cmd(fp.CMD_INFO))
    pump(s, p, "INFO bootloader", 5)
elif a.cmd == "status":
    s.write(fp.make_cmd(fp.CMD_STATUS))
    pump(s, p, "REC state", 5)
elif a.cmd == "stop":
    s.write(fp.make_cmd(fp.CMD_REC_STOP))
    pump(s, p, ("REC stopped", "REC not recording"), 10)
elif a.cmd == "fieldtest":
    s.write(fp.make_cmd(fp.CMD_FIELD_TEST, struct.pack("<II", a.setup, a.seconds)))
    if pump(s, p, ("FIELDTEST battery", "FIELDTEST refused"), 5) is None:
        sys.exit("no answer")
    t0 = time.time()
    try:
        while time.time() - t0 < a.setup + a.seconds + 30:
            if pump(s, p, "APP done", 0.5, show=("REC", "APP", "RADAR started", "PPG started", "IMU started", "FIELD")):
                break
    except Exception as e:                               # the port vanishes when the board enters Stop mode
        print(f"  (USB gone: {type(e).__name__})")
    time.sleep(2)
    port, _ = fp.find_port()
    print("board asleep: USB port gone (as expected)" if not port else "USB port still present - board did NOT sleep")
    print("unplug + replug USB-C, then: python host/fw1.py collect")
    sys.exit(0)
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
                ans = input(f"Erase anyway? The {n} recording(s) are saved above. Type ERASE to erase, Enter to keep: ")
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
    s.write(fp.make_cmd(fp.CMD_REC_START, struct.pack("<I", a.seconds)))
    line = pump(s, p, ("REC duration", "REC refused"), 10)
    if not line or line.startswith("REC refused"):
        s.close()
        sys.exit("recording did not start")
    if a.no_wait:
        print("recording runs on the board; use 'fw1.py stop' / 'fw1.py status' / 'fw1.py dump'")
        s.close()
        sys.exit(0)
    secs = int(line.split("duration ")[1].split()[0])
    print(f"recording {secs} s ... (Ctrl+C = stop early)", flush=True)
    t0, nxt, end = time.time(), 5, None
    try:
        while end is None and time.time() - t0 < secs + 30:
            end = pump(s, p, "REC stopped", 0.2, show=("REC", "RADAR config", "RADAR started", "PPG started",
                                                         "IMU started", "CMD"))
            if time.time() - t0 >= nxt and end is None:
                print(f"  {nxt} s", flush=True)
                nxt += 5
    except KeyboardInterrupt:
        print("stopping ...", flush=True)
        s.write(fp.make_cmd(fp.CMD_REC_STOP))
        end = pump(s, p, "REC stopped", 10)
    if end is None:
        s.close()
        sys.exit("no 'REC stopped' from the board - check 'fw1.py status'")
    if not a.no_dump:
        stream, rep_ = dump_all(s, p)
        caps, problems = build_all(stream, rep_, a.name)
        print("all recordings on the flash were read (use 'collect' to erase them)")
        if problems:
            print("CHECKS FAILED:\n  " + "\n  ".join(problems))
s.close()
