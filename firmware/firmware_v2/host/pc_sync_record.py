"""Record the board (radar + PPG + IMU over USB) and the Polar H10 (ECG + ACC + HR over Bluetooth) together and
align them through the PC clock - no sync knocks.

  python host/pc_sync_record.py                     120 s recording (board on USB, H10 worn, phone Bluetooth off)
  python host/pc_sync_record.py --seconds 60
  python host/pc_sync_record.py --analyse captures/pcsync_<time>    redo the alignment from the saved files

How it works. Both devices talk to this PC; every packet from both is stamped on arrival with the PC's
high-resolution counter (time.perf_counter_ns = QueryPerformanceCounter, 0.1 us; the wall clock on this PC only
ticks every 15.6 ms, so it is not used for timing).
  board: every 0.5 s the PC sends a STATUS request; the reply carries the board clock (TIM2, us). The board created
         the reply between send and receive, so  pc = (t_send + t_recv) / 2  within +-RTT/2. A line
         pc = a * board + b is fitted through the replies with the shortest round trips -> offset + drift.
  H10:   every ECG/ACC frame carries the H10 clock (ns, last sample of the frame). Bluetooth delivery only adds delay,
         so the lower envelope of (arrival - H10 time) is the fastest delivery; a line through the minimum of every
         10 s window gives offset + drift. NOT observable: the fastest delivery latency itself (H10 sample ->
         notification on the PC). The H10 data is therefore placed that much too LATE on the board clock (expected
         order of 10 ms, unmeasured). For HR / HRV beat pairing this does not matter; for PTT / BP, calibrate it
         once against a knock session (sync_h10.py).
The recording itself is read back from the board's flash (complete copy; the USB stream is used for timing only).

Output: captures/pcsync_<time>/   the board recording in the usual layout (RadarIfxAvian_00, Max86174_00,
Bmi270_00, radar_timestamps_us.npy, ...) plus
  PolarH10/   ecg.npy (uV) + ecg_timestamps_us.npy, acc.npy (mg) + acc_timestamps_us.npy, hr.csv - on the BOARD clock
  PolarH10/raw/   H10 text files (Polar Sensor Logger columns), h10_frames.csv, h10_hr.csv (PC arrival times)
  timing/board_pings.csv   raw ping data;   sync_pc.json   fits + quality numbers
  aligned/   every stream interpolated at the radar frame times (align_streams.py; 200 rows/s since 2026-12-11)
"""

import argparse
import asyncio
import csv
import datetime
import json
import os
import struct
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import align_streams  # noqa: E402
import capture_lib  # noqa: E402
import fw2  # noqa: E402
import fyp_proto as fp  # noqa: E402
import h10_logger as hl  # noqa: E402
import session_lib  # noqa: E402

OUT = os.path.abspath(os.path.join(HERE, "..", "captures"))
PING_S = 0.5  # STATUS ping interval (s)
WIN_NS = 5_000_000_000  # H10 envelope window


# ------------------------------------------------------------------------------------------------ board (USB)


class Board:
    """Reads the board's USB stream in a thread, stamps packets on arrival, pings STATUS for the clock fit.

    Attributes:
        s: the open serial port.
        lines: (pc_ns, board_us, text) of every log line.
        counts: live radar / PPG / IMU packet counts (keys 3, 4, 5).
        pings: (t_send_ns, t_recv_ns, board_us) of every answered STATUS ping.
        error: the exception that ended the reader or pinger thread (USB lost), else None.
    """

    def __init__(self, unwrap=None, pings=None, lines=None):
        """Open the board's CDC port; the threads start with start().

        Args:
            unwrap / pings / lines: pass the previous Board's to continue after a USB unplug + replug.

        Raises:
            SystemExit: if no board is found.
        """
        port, _ = fp.find_port()
        if not port:
            raise SystemExit("board not found (USB 0483:5740) - is it connected and running firmware v2?")
        self.s = fp.open_port(port)
        self.s.timeout = 0.002
        self.p = fp.Parser()
        self.unwrap = unwrap or fp.Unwrap32()
        self.wlock = threading.Lock()
        self.stop_ev = threading.Event()
        self.lines = lines if lines is not None else []  # (pc_ns, board_us, text)
        self.counts = {3: 0, 4: 0, 5: 0}  # live radar / PPG / IMU packets
        self.pings = pings if pings is not None else []  # (t_send_ns, t_recv_ns, board_us)
        self._ping = None
        self._ping_ev = threading.Event()
        self.error = None

    def start(self):
        """Clear the input buffer and start the reader and pinger threads."""
        time.sleep(0.2)
        self.s.reset_input_buffer()
        self.threads = [
            threading.Thread(target=self._read, daemon=True),
            threading.Thread(target=self._pinger, daemon=True),
        ]
        for t in self.threads:
            t.start()

    def cmd(self, payload):
        """Send a command packet (serialised with the pinger's writes)."""
        with self.wlock:
            self.s.write(payload)

    def _read(self):
        """Reader thread: stamp and store log lines, match STATUS replies to pings, count sensor packets."""
        while not self.stop_ev.is_set():
            try:
                data = self.s.read(self.s.in_waiting or 1)
            except Exception as e:  # USB lost
                self.error = e
                self._ping_ev.set()
                return
            if not data:
                continue
            t = time.perf_counter_ns()
            for typ, seq, ts, pl in self.p.feed(data):
                if typ == 2:
                    line = pl.decode(errors="replace")
                    us = self.unwrap(ts)
                    self.lines.append((t, us, line))
                    t_send = self._ping
                    if line.startswith("STATUS mode=") and t_send is not None:
                        self.pings.append((t_send, t, us))
                        self._ping = None
                        self._ping_ev.set()
                elif typ in self.counts:
                    self.counts[typ] += 1

    def _pinger(self):
        """Pinger thread: send CMD_STATUS, wait up to 1 s for the reply, then PING_S, until stopped or USB lost."""
        while not self.stop_ev.is_set() and self.error is None:
            self._ping_ev.clear()
            try:
                with self.wlock:
                    self._ping = time.perf_counter_ns()
                    self.s.write(fp.make_cmd(fp.CMD_STATUS))
            except Exception as e:  # USB lost
                self.error = self.error or e
                self._ping = None
                return
            self._ping_ev.wait(1.0)
            self._ping = None
            self.stop_ev.wait(PING_S)

    def wait_line(self, prefixes, timeout, since=0):
        """Wait for a log line (index >= since) starting with prefixes; return it, or None on timeout / USB loss."""
        t_end = time.time() + timeout
        while time.time() < t_end and self.error is None:
            for i in range(since, len(self.lines)):
                if self.lines[i][2].startswith(prefixes):
                    return self.lines[i][2]
            time.sleep(0.05)
        return None

    async def await_line(self, prefixes, timeout, since=0):
        """Like wait_line, but keeps the asyncio loop (Bluetooth callbacks) running."""
        t_end = time.time() + timeout
        while time.time() < t_end and self.error is None:
            for i in range(since, len(self.lines)):
                if self.lines[i][2].startswith(prefixes):
                    return self.lines[i][2]
            await asyncio.sleep(0.05)
        return None

    def stop(self):
        """Stop and join both threads and set a 50 ms read timeout; the port stays open."""
        self.stop_ev.set()
        self._ping_ev.set()
        for t in self.threads:
            t.join(2)
        try:
            self.s.timeout = 0.05
        except Exception:  # port already gone (unplugged)
            pass


class MemStream(hl.StreamFile):
    """StreamFile that also keeps the H10 sample times (sensor ns) and values in memory."""

    def __init__(self, *a):
        super().__init__(*a)
        self.t, self.v = [], []

    def write(self, phone, ts_last, samples):
        """Append the frame's sample times and values to self.t / self.v, then write it like StreamFile."""
        n = len(samples)
        if not n:
            return
        if self.last_ts is not None and 0 < ts_last - self.last_ts < 2_000_000_000:
            step = (ts_last - self.last_ts) / n
        else:
            step = 1e9 / self.fs
        for i, s in enumerate(samples):
            self.t.append(round(ts_last - (n - 1 - i) * step))
            self.v.append(s if isinstance(s, list) else [s])
        super().write(phone, ts_last, samples)


# ------------------------------------------------------------------------------------------------ recording


async def record(a, cap):
    """Record the board and the H10 together, then build the capture folder cap from the board's flash.

    Connects the H10 and starts ECG + ACC + HR, (with --go-file waits for that file and then for the board),
    records a.seconds on the board while both streams are stamped with the PC clock, saves the H10 files and
    timing/board_pings.csv + board_log.csv, and reads the recording back from the flash.

    Args:
        a: parsed command-line arguments.
        cap: capture folder.

    Returns:
        True if the board reported "REC stopped".

    Raises:
        SystemExit: when the H10 or the board fails (messages say what was kept).
    """
    if a.go_file and os.path.exists(a.go_file):
        os.remove(a.go_file)  # a stale go file must not start the recording at once
    raw = os.path.join(cap, "PolarH10", "raw")
    os.makedirs(raw, exist_ok=True)
    os.makedirs(os.path.join(cap, "timing"), exist_ok=True)

    def open_board_checked():
        """Open and start a Board; exit if it does not answer STATUS within 3 s."""
        b = Board()
        b.start()
        if b.wait_line("STATUS mode=", 3) is None:
            b.stop()
            raise SystemExit(f"board does not answer STATUS ({b.error or 'timeout'})")
        print(f"board answers (USB); {len(b.pings)} ping(s) so far", flush=True)
        return b

    # With --go-file the H10 is connected first and the board is looked for only at GO (it may be plugged in later)
    board = None if a.go_file else open_board_checked()

    ecg = MemStream(os.path.join(raw, "H10_ECG.txt"), "Phone timestamp;sensor timestamp [ns];ecg [uV]", hl.ECG_FS)
    acc = MemStream(
        os.path.join(raw, "H10_ACC.txt"), "Phone timestamp;sensor timestamp [ns];X [mg];Y [mg];Z [mg]", hl.ACC_FS
    )
    files = {hl.ECG: ecg, hl.ACC: acc}
    frames = open(os.path.join(raw, "h10_frames.csv"), "w", newline="")
    frames.write("pc_ns;type;sensor_ts_ns;n\n")
    hrf = open(os.path.join(raw, "h10_hr.csv"), "w", newline="")
    hrf.write("pc_ns;hr_bpm;rr_ms\n")
    st = {"hr": None}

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

    rec_ok = False
    try:
        target = await hl.find(a.name, a.scan_time)
        async with hl.h10_connection(target, True, lambda _: None, a.scan_time) as cl:
            await asyncio.sleep(2)  # let Windows finish pairing / MTU (see h10_logger)
            t_m = time.monotonic()
            while cl.mtu_size <= 23 and time.monotonic() - t_m < 5:
                await asyncio.sleep(0.1)
            cp = asyncio.Queue()
            await cl.start_notify(hl.PMD_CP, lambda _, d: cp.put_nowait(bytes(d)))
            await cl.start_notify(hl.PMD_DATA, on_pmd)
            for m in (hl.ECG, hl.ACC):
                await cl.write_gatt_char(hl.PMD_CP, hl.START[m], response=True)
                r = await asyncio.wait_for(cp.get(), 10)
                if len(r) >= 4 and r[0] == 0xF0 and r[3] != 0:
                    raise SystemExit(f"H10 refused {hl.STREAM_NAME[m]} ({hl.CP_ERRORS.get(r[3], r[3])})")
            await cl.start_notify(hl.HR_MEAS, on_hr)
            t_w = time.monotonic()
            while (not ecg.n or not acc.n) and time.monotonic() - t_w < 8:
                await asyncio.sleep(0.2)
            if not ecg.n or not acc.n:
                raise SystemExit("H10 accepted the start but sends no ECG/ACC - nothing recorded; run again")
            print(f"H10 streaming (ECG {ecg.n}, ACC {acc.n} samples)", flush=True)
            if a.go_file:  # hold the H10 link until the wearer is ready
                print(f"WAITING - the recording starts when {a.go_file} exists", flush=True)
                t_g, nxt_g = time.monotonic(), 0.0
                while not os.path.exists(a.go_file):
                    if not cl.is_connected:
                        raise SystemExit("H10 disconnected while waiting - nothing recorded; run again")
                    if time.monotonic() - t_g >= nxt_g:
                        print(
                            f"  waiting {nxt_g:4.0f} s | H10 HR {st['hr']} ECG {ecg.n} ACC {acc.n} | board on USB: "
                            f"{'yes' if fp.find_port()[0] else 'NO'}",
                            flush=True,
                        )
                        nxt_g += 15
                    await asyncio.sleep(0.2)
                print("GO", flush=True)
                t_b = time.monotonic()
                while board is None:  # the board may have been plugged in only now
                    if fp.find_port()[0]:
                        b = Board()
                        b.start()
                        if await b.await_line("STATUS mode=", 3) is None:
                            b.stop()
                            raise SystemExit(f"board does not answer STATUS ({b.error or 'timeout'})")
                        board = b
                        print(f"board answers (USB); {len(board.pings)} ping(s) so far", flush=True)
                    elif time.monotonic() - t_b > 120:
                        raise SystemExit("board not on USB within 2 min after GO - nothing recorded")
                    else:
                        if int(time.monotonic() - t_b) % 10 == 0:
                            print("  board not on USB - plug it in", flush=True)
                        await asyncio.sleep(1.0)
            print("pre-roll 5 s ...", flush=True)
            await asyncio.sleep(5)

            n0 = len(board.lines)
            board.cmd(fp.make_cmd(fp.CMD_REC_START, int(a.seconds).to_bytes(4, "little")))
            # Never block here: the H10 notifications are stamped in this loop (2026-12-10 run: a blocking wait
            # held them back for the whole recording, so their arrival times were useless)
            line = await board.await_line(("REC duration", "REC refused"), 10, n0)
            if not line or line.startswith("REC refused"):
                raise SystemExit(f"board did not start recording: {line or board.error or 'no answer'}")
            started = await board.await_line("REC started", 1, n0) or ""
            print(f"BOARD {started}")
            print(f"RECORDING {a.seconds} s - sit still, wrist resting")
            t0, c0, nxt = time.monotonic(), dict(board.counts), 5
            while time.monotonic() - t0 < a.seconds + 30:
                if board.error:
                    raise SystemExit(
                        f"USB connection to the board lost: {board.error} (the flash keeps what was "
                        f"recorded; read it with fw2.py dump)"
                    )
                if await board.await_line("REC stopped", 0.2, n0):
                    break
                if time.monotonic() - t0 >= nxt:
                    c = {k: board.counts[k] - c0[k] for k in c0}
                    rtt = [(p[1] - p[0]) / 1e6 for p in board.pings[-10:]] or [float("nan")]
                    print(
                        f"  {nxt:4d} s | H10 HR {st['hr']} ECG {ecg.n} ACC {acc.n} | board live: radar {c[3]} "
                        f"PPG {c[4]} IMU {c[5]} pkts | ping RTT min {min(rtt):.1f} ms",
                        flush=True,
                    )
                    nxt += 5
            else:
                raise SystemExit("no 'REC stopped' from the board")
            rec_ok = True
            print("board recording done; post-roll 3 s ...")
            await asyncio.sleep(3)
            for m in (hl.ECG, hl.ACC):
                try:
                    await cl.write_gatt_char(hl.PMD_CP, bytes([0x03, m]), response=True)
                except Exception:
                    pass
    finally:
        frames.close()
        hrf.close()
        ecg.close()
        acc.close()
        if board is None:  # stopped before the board was opened (--go-file)
            print(f"no board recording; the H10 files are in {raw}")
        else:
            board.stop()
            with open(os.path.join(cap, "timing", "board_pings.csv"), "w", newline="") as f:
                f.write("t_send_ns;t_recv_ns;board_us\n")
                for p in board.pings:
                    f.write(f"{p[0]};{p[1]};{p[2]}\n")
            with open(os.path.join(cap, "timing", "board_log.csv"), "w", newline="", encoding="utf-8") as f:
                f.write("pc_ns;board_us;line\n")
                for t, us, line in board.lines:
                    f.write(f"{t};{us};{line.replace(';', ',')}\n")

    # ---- read the recording back from the flash ----
    print("reading the board's flash ...")
    p = fp.Parser()
    fw2.pump(board.s, p, None, 0.5, show=())
    stream, rep = fw2.dump_all(board.s, p)
    board.s.close()
    raw_dir = os.path.join(OUT, "flash_raw")
    os.makedirs(raw_dir, exist_ok=True)
    open(os.path.join(raw_dir, os.path.basename(cap) + ".bin"), "wb").write(stream)
    fparser = fp.Parser()
    pkts = fparser.feed(stream)
    key = started.split(" at ")[0] if started else "REC started"
    idx = [i for i, pk in enumerate(pkts) if pk[0] == 2 and pk[3].decode(errors="replace").startswith(key)]
    if not idx:
        raise SystemExit(f"'{key}' not found in the flash data")
    i0 = idx[-1]
    nxt_start = next(
        (i for i in range(i0 + 1, len(pkts)) if pkts[i][0] == 2 and pkts[i][3].startswith(b"REC started")), len(pkts)
    )
    _, info = capture_lib.build(
        pkts[i0:nxt_start],
        OUT,
        "pcsync_",
        datetime.datetime.now().astimezone(),
        source="flash dump (firmware v2), PC-clock sync with Polar H10",
        extra_info={"flash_dump": dict(rep, stream_crc_errors=fparser.crc_errors)},
        cap_dir=cap,
    )
    print(f"board recording -> {cap}")
    for k in ("radar", "ppg", "imu"):
        d = info.get(k)
        if not d:
            print(f"  {k:5s} -")
            continue
        n = d.get("frames", d.get("samples"))
        gaps = d.get("frame_idx_gaps", d.get("service_idx_gaps", d.get("idx_gaps", 0)))
        print(f"  {k:5s} {n:6d}  gaps {gaps}" + (f"  rate {d['rate_hz']:.2f} Hz" if "rate_hz" in d else ""))
    return rec_ok


# ------------------------------------------------------------------------------------------------ walk (battery)


async def _h10_streams(cl, on_pmd, on_hr, ecg, acc):
    """Start ECG + ACC (PMD) and HR notifications and wait up to 8 s until both PMD streams deliver samples.

    Raises:
        SystemExit: if the H10 refuses a stream or sends no ECG/ACC.
    """
    await asyncio.sleep(2)  # let Windows finish pairing / MTU (see h10_logger)
    t_m = time.monotonic()
    while cl.mtu_size <= 23 and time.monotonic() - t_m < 5:
        await asyncio.sleep(0.1)
    cp = asyncio.Queue()
    await cl.start_notify(hl.PMD_CP, lambda _, d: cp.put_nowait(bytes(d)))
    await cl.start_notify(hl.PMD_DATA, on_pmd)
    for m in (hl.ECG, hl.ACC):
        await cl.write_gatt_char(hl.PMD_CP, hl.START[m], response=True)
        r = await asyncio.wait_for(cp.get(), 10)
        if len(r) >= 4 and r[0] == 0xF0 and r[3] != 0:
            raise SystemExit(f"H10 refused {hl.STREAM_NAME[m]} ({hl.CP_ERRORS.get(r[3], r[3])})")
    await cl.start_notify(hl.HR_MEAS, on_hr)
    t_w = time.monotonic()
    while (not ecg.n or not acc.n) and time.monotonic() - t_w < 8:
        await asyncio.sleep(0.2)
    if not ecg.n or not acc.n:
        raise SystemExit("H10 accepted the start but sends no ECG/ACC - nothing recorded; run again")


def _open_board_drained(unwrap, pings, lines, drain_s=2.0):
    """After a replug: drop what the board had queued for USB while unplugged, then start reading + pinging."""
    b = Board(unwrap, pings, lines)
    t_end = time.time() + drain_s
    while time.time() < t_end:
        b.s.read(b.s.in_waiting or 1)
    b.start()
    return b


async def record_walk(a, sess):
    """Record a battery session with the H10, reading the board clock before the unplug and after the replug.

    Battery session started over USB; USB is unplugged during PRE (board runs on its battery) and plugged back in
    during POST or later. The board clock is read before the unplug and after the replug (clock handshakes); the H10
    streams to the PC throughout (stay within Bluetooth range of the PC). Writes timing/handshake.json,
    board_pings.csv and board_log.csv, then builds the session folder with finish_session().

    Args:
        a: parsed command-line arguments (pre, seconds, post, name, scan_time).
        sess: session folder.
    """
    raw = os.path.join(sess, "PolarH10", "raw")
    os.makedirs(raw, exist_ok=True)
    os.makedirs(os.path.join(sess, "timing"), exist_ok=True)
    unwrap, pings, lines = fp.Unwrap32(), [], []
    board = Board(unwrap, pings, lines)
    board.start()
    if board.wait_line("STATUS mode=", 3) is None:
        board.stop()
        raise SystemExit(f"board does not answer STATUS ({board.error or 'timeout'})")
    st0 = next(l for _, _, l in reversed(lines) if l.startswith("STATUS mode="))
    if "mode=pc" not in st0 or "session=off" not in st0:
        board.stop()
        raise SystemExit(f"board not idle in PC mode ({st0}) - unplug battery + USB, plug USB first, then the battery")
    print(f"board answers (USB): {st0}")

    ecg = MemStream(os.path.join(raw, "H10_ECG.txt"), "Phone timestamp;sensor timestamp [ns];ecg [uV]", hl.ECG_FS)
    acc = MemStream(
        os.path.join(raw, "H10_ACC.txt"), "Phone timestamp;sensor timestamp [ns];X [mg];Y [mg];Z [mg]", hl.ACC_FS
    )
    files = {hl.ECG: ecg, hl.ACC: acc}
    frames = open(os.path.join(raw, "h10_frames.csv"), "w", newline="")
    frames.write("pc_ns;type;sensor_ts_ns;n\n")
    hrf = open(os.path.join(raw, "h10_hr.csv"), "w", newline="")
    hrf.write("pc_ns;hr_bpm;rr_ms\n")
    st = {"hr": None}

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

    started, hs = "", {"n_start_pings": None, "reset": False, "t_unplug_s": None, "t_replug_s": None}
    total = a.pre + a.seconds + a.post
    try:
        target = await hl.find(a.name, a.scan_time)
        async with hl.h10_connection(target, True, lambda _: None, a.scan_time) as cl:
            await _h10_streams(cl, on_pmd, on_hr, ecg, acc)
            print(f"H10 streaming (ECG {ecg.n}, ACC {acc.n} samples)")
            n0 = len(lines)
            board.cmd(fp.make_cmd(fp.CMD_SESSION, struct.pack("<III", a.pre, a.seconds, a.post)))
            line = await board.await_line(("SESSION started", "SESSION refused"), 10, n0)
            if not line or line.startswith("SESSION refused"):
                raise SystemExit(f"board did not start the session: {line or board.error or 'no answer'}")
            started = next((l for _, _, l in lines[n0:] if l.startswith("REC started")), "")
            t_s = time.monotonic()
            print(f"BOARD {line}")
            print(
                f">>> UNPLUG USB NOW (keep the battery in), stay seated. LED 1 blink/2 s = wait; LED steady = WALK "
                f"{a.seconds} s; LED 2 blinks/2 s = stop, sit down, plug USB back in.",
                flush=True,
            )
            closed, nxt = False, 10
            while board.error is None:  # 1) still on USB
                await asyncio.sleep(0.2)
                if any(l.startswith("SESSION closed") for _, _, l in lines[n0:]):
                    closed = True
                    break
                el = time.monotonic() - t_s
                if el >= nxt:
                    print(
                        f"  {el:4.0f} s | still on USB (unplug it; the board records on its battery) | "
                        f"H10 ECG {ecg.n}",
                        flush=True,
                    )
                    nxt += 10
            if not closed:
                hs["t_unplug_s"] = round(time.monotonic() - t_s, 1)
                hs["n_start_pings"] = len(pings)
                board.stop()
                try:
                    board.s.close()
                except Exception:
                    pass
                print(
                    f"USB unplugged at {hs['t_unplug_s']:.0f} s ({len(pings)} clock pings before). Board on battery.",
                    flush=True,
                )
                nxt = 15
                while fp.find_port()[0] is None:  # 2) unplugged
                    await asyncio.sleep(0.5)
                    el = time.monotonic() - t_s
                    if el >= nxt:
                        ph = (
                            "PRE: sit"
                            if el < a.pre
                            else "RECORDING: walk" if el < a.pre + a.seconds else "POST: stop, sit, plug USB back in"
                        )
                        print(f"  {el:4.0f} s | {ph} | H10 HR {st['hr']} ECG {ecg.n} ACC {acc.n}", flush=True)
                        nxt += 15
                hs["t_replug_s"] = round(time.monotonic() - t_s, 1)
                await asyncio.sleep(2)  # let Windows finish enumerating
                nl = len(lines)
                board = _open_board_drained(unwrap, pings, lines)
                if await board.await_line("STATUS mode=", 5, nl) is None:
                    raise SystemExit("board does not answer after the replug (flash data is kept: fw2.py dump)")
                f0 = fit_board(pings[: hs["n_start_pings"]])
                p = pings[hs["n_start_pings"]]
                pred = f0["x0"] + ((p[0] + p[1]) / 2 - f0["y0"] - f0["b"]) / f0["a"]
                jump_ms = (p[2] - pred) / 1e3
                hs["clock_jump_ms_at_replug"] = round(jump_ms, 3)
                if abs(jump_ms) > 100:
                    hs["reset"] = True
                    print(
                        f"WARNING: the board clock jumped {jump_ms / 1e3:+.1f} s at the replug: the board RESTARTED "
                        f"(power glitch at unplug/replug?). The flash keeps what was recorded; only the start clock "
                        f"handshake is used.",
                        flush=True,
                    )
                else:
                    print(
                        f"USB back at {hs['t_replug_s']:.0f} s; board clock continuous ({jump_ms:+.2f} ms vs the "
                        f"start handshake)",
                        flush=True,
                    )
                    t_end = time.monotonic() + max(10, total + 60 - (time.monotonic() - t_s))
                    while time.monotonic() < t_end:  # 3) wait for the session to close
                        last = next((l for _, _, l in reversed(lines) if l.startswith("STATUS mode=")), "")
                        if "session=off" in last:
                            break
                        await asyncio.sleep(0.5)
            print("session over on the board; 10 s more clock pings ...", flush=True)
            await asyncio.sleep(10)
            for m in (hl.ECG, hl.ACC):
                try:
                    await cl.write_gatt_char(hl.PMD_CP, bytes([0x03, m]), response=True)
                except Exception:
                    pass
    finally:
        frames.close()
        hrf.close()
        ecg.close()
        acc.close()
        board.stop()
        hs["n_pings"] = len(pings)
        json.dump(hs, open(os.path.join(sess, "timing", "handshake.json"), "w"), indent=1)
        with open(os.path.join(sess, "timing", "board_pings.csv"), "w", newline="") as f:
            f.write("t_send_ns;t_recv_ns;board_us\n")
            for p in pings:
                f.write(f"{p[0]};{p[1]};{p[2]}\n")
        with open(os.path.join(sess, "timing", "board_log.csv"), "w", newline="", encoding="utf-8") as f:
            f.write("pc_ns;board_us;line\n")
            for t, us, line in lines:
                f.write(f"{t};{us};{line.replace(';', ',')}\n")

    finish_session(board.s, sess, started, hs)


def finish_session(ser, sess, started, hs, raw=None):
    """Read the flash over `ser` (or take the saved flash dump `raw`) and build the session folder.

    The session is built (session_lib.build_session) from the recording that began with the log line `started`
    (default: the last recording); hs is stored as "clock_handshake" in the capture info.
    """
    if raw:
        stream, rep = open(raw, "rb").read(), {"raw": os.path.abspath(raw)}
        print(f"using the saved flash dump {raw} ({len(stream) / 1e6:.1f} MB)", flush=True)
    else:
        print("reading the board's flash ...", flush=True)
        p = fp.Parser()
        fw2.pump(ser, p, None, 0.5, show=())
        stream, rep = fw2.dump_all(ser, p)
        ser.close()
        raw_dir = os.path.join(OUT, "flash_raw")
        os.makedirs(raw_dir, exist_ok=True)
        open(os.path.join(raw_dir, os.path.basename(sess) + ".bin"), "wb").write(stream)
    fparser = fp.Parser()
    pkts = fparser.feed(stream)
    key = started.split(" at ")[0] if started else "REC started"
    idx = [i for i, pk in enumerate(pkts) if pk[0] == 2 and pk[3].decode(errors="replace").startswith(key)]
    if not idx:
        raise SystemExit(f"'{key}' not found in the flash data")
    i0 = idx[-1]
    i1 = next(
        (i for i in range(i0 + 1, len(pkts)) if pkts[i][0] == 2 and pkts[i][3].startswith(b"REC started")), len(pkts)
    )
    stamp_dt = datetime.datetime.strptime(os.path.basename(sess).split("_")[-1], "%Y%m%d-%H%M%S").astimezone()
    out, summary, probs, notes = session_lib.build_session(
        pkts[i0:i1],
        OUT,
        "walk_",
        stamp_dt,
        {"flash_dump": dict(rep, stream_crc_errors=fparser.crc_errors), "clock_handshake": hs},
    )
    print("\n".join(summary))
    for n_ in notes:
        print("  note: " + n_)
    for x in probs:
        print("  PROBLEM: " + x)
    if os.path.abspath(out) != os.path.abspath(sess):
        print(f"  (session folder {out} differs from {sess})")


# ------------------------------------------------------------------------------------------------ alignment


def _read_csv(path):
    """Return the non-empty rows of a ';' separated file, without its header line."""
    with open(path, newline="") as f:
        r = csv.reader(f, delimiter=";")
        next(r)
        return [row for row in r if row]


def fit_board(pings):
    """Fit pc_ns = a * board_us + b through the shortest round trips.

    The PC time of each reply is (t_send + t_recv) / 2; pings with RTT <= max(30th percentile, min + 0.5 ms) are used.
    x and y are taken relative to the first ping (x0, y0).

    Args:
        pings: (t_send_ns, t_recv_ns, board_us) tuples.

    Returns:
        Dict with a, b, x0, y0 and the RTT / residual / drift quality numbers.
    """
    P = np.array(pings, dtype=np.int64)
    rtt = (P[:, 1] - P[:, 0]) / 1e6
    sel = rtt <= max(np.percentile(rtt, 30), rtt.min() + 0.5)
    x0, y0 = int(P[0, 2]), int(P[0, 0])
    x = (P[sel, 2] - x0).astype(float)
    y = (P[sel, 0] + P[sel, 1]) / 2 - y0
    a, b = np.polyfit(x, y, 1)
    res = (y - (a * x + b)) / 1e6
    return {
        "a": a,
        "b": b,
        "x0": x0,
        "y0": y0,
        "n_pings": len(P),
        "n_used": int(sel.sum()),
        "rtt_ms_min": float(rtt.min()),
        "rtt_ms_median": float(np.median(rtt)),
        "rtt_ms_used_max": float(rtt[sel].max()),
        "residual_ms_std": float(res.std()),
        "residual_ms_maxabs": float(np.abs(res).max()),
        "drift_ppm_pc_vs_board": float((a / 1000 - 1) * 1e6),
    }


def fit_h10(frames):
    """Fit pc_ns = a * h10_ns + b along the lower envelope of the delivery delay.

    Takes the fastest-delivered frame of every WIN_NS window (with >= 3 frames), drops windows more than 50 ms above
    the overall fastest, fits a line (two 10 ms outlier passes; slope 1 with fewer than 2 windows) and shifts it down
    onto the fastest delivery.

    Args:
        frames: rows of h10_frames.csv (pc_ns, type, sensor_ts_ns, n).

    Returns:
        Dict with a, b, x0, y0 and the envelope / delay / drift quality numbers.
    """
    F = np.array([[int(r[0]), int(r[2])] for r in frames], dtype=np.int64)
    x0, y0 = int(F[0, 1]), int(F[0, 0])
    x = (F[:, 1] - x0).astype(float)
    y = (F[:, 0] - y0).astype(float)
    d = y - x  # delivery delay + (small) clock drift
    w = np.floor(x / WIN_NS).astype(int)
    keys = [k for k in np.unique(w) if np.sum(w == k) >= 3]
    mins = np.array([np.flatnonzero(w == k)[np.argmin(d[w == k])] for k in keys])
    n_win = len(mins)
    # Drop windows whose fastest delivery is far above the overall fastest: frames not stamped on arrival
    # (event loop held up) or a stalled link. Clock drift stays far below 50 ms over a recording.
    mins = mins[d[mins] <= d[mins].min() + 50e6]
    if len(mins) >= 2:
        a, b = np.polyfit(x[mins], y[mins], 1)
        for _ in range(2):
            r = y[mins] - (a * x[mins] + b)
            ok = np.abs(r - np.median(r)) < 10e6
            if ok.sum() >= 2:
                mins = mins[ok]
                a, b = np.polyfit(x[mins], y[mins], 1)
    else:
        a, b = 1.0, float(d[mins].min())
    rm = (y[mins] - (a * x[mins] + b)) / 1e6
    b += rm.min() * 1e6  # line touches the fastest delivery
    rm = (y[mins] - (a * x[mins] + b)) / 1e6
    r = (y - (a * x + b)) / 1e6
    live = r < 1000  # frames stamped on arrival (not held up > 1 s)
    return {
        "a": a,
        "b": b,
        "x0": x0,
        "y0": y0,
        "n_frames": len(F),
        "n_frames_held_up": int((~live).sum()),
        "n_windows": n_win,
        "n_windows_used": len(mins),
        "windows_used_s": [round(float(x[i]) / 1e9, 1) for i in sorted(mins)],
        "envelope_ms_std": float(rm.std()),
        "envelope_ms_range": float(rm.max() - rm.min()),
        "delay_above_envelope_ms_median": float(np.median(r[live])),
        "delay_above_envelope_ms_p95": float(np.percentile(r[live], 95)),
        "drift_ppm_h10_vs_pc": float((a - 1) * 1e6),
    }


def load_h10_txt(path, kind):
    """Load an H10 text file (h10_logger columns); rows that do not parse are skipped.

    Returns:
        (sensor timestamps [ns] int64, values): values rows are [x, y, z] for kind "acc", else [ecg].
    """
    t, v = [], []
    for row in _read_csv(path):
        try:
            t.append(int(row[1]))
            v.append([float(x) for x in row[2:5]] if kind == "acc" else [float(row[2])])
        except (ValueError, IndexError):
            continue
    return np.array(t, dtype=np.int64), np.array(v)


def _ref_timestamps(cap):
    """Return (timestamps, path) of the board-clock times that define the recording.

    Radar frames, else PPG, else IMU (PPG-only sweep runs). Raises SystemExit if none is found.
    """
    import glob

    for pat in (
        "radar_timestamps_us.npy",
        os.path.join("round*", "radar_timestamps_us.npy"),
        os.path.join("Max86174_00", "ppg_timestamps_us.npy"),
        os.path.join("Bmi270_00", "imu_timestamps_us.npy"),
    ):
        hits = sorted(glob.glob(os.path.join(cap, pat)))
        if hits:
            return np.load(hits[0]), hits[0]
    raise SystemExit(f"no radar / PPG / IMU timestamps in {cap}")


def analyse(cap, src=None, board_us_start=None, margin_s=5.0):
    """Put the H10 data on the board clock of the recording in cap.

    Writes PolarH10/ (ecg, acc, hr.csv on the board clock) and sync_pc.json into cap, then runs align_streams.

    Args:
        cap: capture folder of the board recording.
        src: folder with timing/ and PolarH10/raw/ when those cover more than this recording (ppg_sweep.py: one H10
            session over many board recordings; default cap).
        board_us_start: the recording's "REC started" time on the live board clock (Board.lines, unwrapped over the
            whole session) -> exact 2^32 wrap shift, clock fits from the pings / H10 frames within 60 s of the
            recording, and the H10 output cropped to the recording +- margin_s.
        margin_s: margin in seconds kept around the recording when src differs from cap.

    Returns:
        The dict written to sync_pc.json.
    """
    src = src or cap
    rt, rt_path = _ref_timestamps(cap)
    pings = [[int(x) for x in r] for r in _read_csv(os.path.join(src, "timing", "board_pings.csv"))]
    hs_path = os.path.join(src, "timing", "handshake.json")
    hs = json.load(open(hs_path)) if os.path.exists(hs_path) else {}
    if hs.get("reset") and hs.get("n_start_pings"):
        pings = pings[: hs["n_start_pings"]]  # board restarted at the replug: only the start handshake
    local = None
    if board_us_start is not None:  # live-clock span of this recording +- 60 s
        local = (board_us_start - 60e6, board_us_start + float(rt[-1] - rt[0]) + 60e6)
        near = [p for p in pings if local[0] <= p[2] <= local[1]]
        if len(near) >= 10:
            pings = near
    bf = fit_board(pings)
    if hs.get("n_start_pings") and not hs.get("reset"):
        bf["handshakes"] = {
            "start_pings": hs["n_start_pings"],
            "end_pings": len(pings) - hs["n_start_pings"],
            "unplugged_s": [hs.get("t_unplug_s"), hs.get("t_replug_s")],
        }
    frames = _read_csv(os.path.join(src, "PolarH10", "raw", "h10_frames.csv"))
    if local is not None:
        pc_lo, pc_hi = (bf["y0"] + bf["a"] * (x - bf["x0"]) + bf["b"] for x in local)
        near = [r for r in frames if pc_lo <= int(r[0]) <= pc_hi]
        if len(near) >= 20:
            frames = near
    hf = fit_h10(frames)

    def pc_to_board(pc_ns):
        """Map PC ns to board us with the board fit."""
        return bf["x0"] + ((np.asarray(pc_ns, dtype=np.int64) - bf["y0"]).astype(float) - bf["b"]) / bf["a"]

    def h10_to_board(h_ns):
        """Map H10 sensor ns to board us (H10 fit to PC time, then the board fit)."""
        pc = hf["y0"] + hf["a"] * (np.asarray(h_ns, dtype=np.int64) - hf["x0"]).astype(float) + hf["b"]
        return bf["x0"] + (pc - bf["y0"] - bf["b"]) / bf["a"]

    out = os.path.join(cap, "PolarH10")
    raw = os.path.join(src, "PolarH10", "raw")
    os.makedirs(out, exist_ok=True)
    te, ve = load_h10_txt(os.path.join(raw, "H10_ECG.txt"), "ecg")
    ta, va = load_h10_txt(os.path.join(raw, "H10_ACC.txt"), "acc")
    be, ba = h10_to_board(te), h10_to_board(ta)
    # Capture timestamps are unwrapped from the recording's first packet: same 2^32 phase as ours?
    if board_us_start is not None:
        shift = round((board_us_start - float(rt[0])) / 2**32) * 2**32
    else:
        shift = round((np.median(be) - np.median(rt)) / 2**32) * 2**32
    be, ba = be - shift, ba - shift
    hr = _read_csv(os.path.join(raw, "h10_hr.csv"))
    hb = pc_to_board([int(r[0]) for r in hr]) - shift if hr else np.zeros(0)
    if src != cap:  # keep only this recording (+- margin) of the H10 session
        lo, hi = rt[0] - margin_s * 1e6, rt[-1] + margin_s * 1e6
        ke, ka = (be >= lo) & (be <= hi), (ba >= lo) & (ba <= hi)
        be, ve, ba, va = be[ke], ve[ke], ba[ka], va[ka]
        keep = [i for i, t in enumerate(hb) if lo <= t <= hi]
        hr, hb = [hr[i] for i in keep], np.asarray(hb)[keep]
    np.save(os.path.join(out, "ecg.npy"), ve[:, 0].astype(np.float32))
    np.save(os.path.join(out, "ecg_timestamps_us.npy"), np.round(be).astype(np.int64))
    np.save(os.path.join(out, "acc.npy"), va.astype(np.float32))
    np.save(os.path.join(out, "acc_timestamps_us.npy"), np.round(ba).astype(np.int64))
    with open(os.path.join(out, "hr.csv"), "w", newline="") as f:
        f.write("board_us_arrival;hr_bpm;rr_ms\n")
        for r, t in zip(hr, hb):
            f.write(f"{int(round(t))};{r[1]};{r[2]}\n")

    in_rec = (be >= rt[0]) & (be <= rt[-1])
    rr = np.array([float(r[2]) for r, t in zip(hr, hb) if r[2] and rt[0] <= t <= rt[-1]])
    res = {
        "method": "PC clock (QueryPerformanceCounter): board by STATUS round trips, H10 by lower envelope of "
        "Bluetooth delivery delay",
        "mapping": "board_us = x0_b + ((pc_ns - y0_b) - b_b) / a_b ;  pc_ns = y0_h + a_h * (h10_ns - x0_h) + b_h",
        "board_fit": bf,
        "h10_fit": hf,
        "wrap_shift_us": int(shift),
        "unobserved_constant": "fastest Bluetooth delivery latency: H10 placed this much too late (expected ~10 ms "
        "order, unmeasured; calibrate against a knock session for PTT/BP work)",
        "recording_board_us": [int(rt[0]), int(rt[-1])],
        "recording_reference": os.path.relpath(rt_path, cap),
        "h10_source": os.path.relpath(src, cap) if src != cap else ".",
        "h10_ecg_samples_in_recording": int(in_rec.sum()),
        "h10_rr_in_recording": int(len(rr)),
        "h10_mean_hr_bpm_in_recording": float(60000 / rr.mean()) if len(rr) else None,
    }
    json.dump(res, open(os.path.join(cap, "sync_pc.json"), "w"), indent=1)
    print(
        f"board clock fit: {bf['n_used']}/{bf['n_pings']} pings, RTT min {bf['rtt_ms_min']:.2f} ms / median "
        f"{bf['rtt_ms_median']:.2f} ms, residual {bf['residual_ms_std']:.3f} ms std, "
        f"drift {bf['drift_ppm_pc_vs_board']:+.1f} ppm"
    )
    print(
        f"H10 clock fit: {hf['n_frames']} frames ({hf['n_frames_held_up']} not stamped on arrival), "
        f"{hf['n_windows_used']}/{hf['n_windows']} windows used at {hf['windows_used_s']} s, envelope spread "
        f"{hf['envelope_ms_std']:.2f} ms std, delay above envelope median {hf['delay_above_envelope_ms_median']:.1f} ms, "
        f"drift {hf['drift_ppm_h10_vs_pc']:+.1f} ppm"
    )
    print(
        f"H10 in the recording window: {int(in_rec.sum())} ECG samples, {len(rr)} RR"
        + (f", mean HR {60000 / rr.mean():.1f} bpm" if len(rr) else "")
    )
    print(
        f"written: {out}\\ecg.npy, ecg_timestamps_us.npy, acc.npy, acc_timestamps_us.npy, hr.csv; {cap}\\sync_pc.json"
    )
    try:
        align_streams.align(cap)
    except Exception as e:  # the synced files above are already written
        print(f"align_streams failed: {e!r}  (run: python host/align_streams.py {cap})")
    return res


def main():
    """Parse the command line and run a recording, a --walk session, --finish or --analyse."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=int, default=120, help="board recording length (default 120)")
    ap.add_argument("--name", default="Polar H10", help="part of the H10's Bluetooth name")
    ap.add_argument("--scan-time", type=float, default=25)
    ap.add_argument("--analyse", metavar="FOLDER", help="only redo the alignment of an earlier recording")
    ap.add_argument(
        "--walk",
        action="store_true",
        help="battery session: unplug USB during PRE, plug it back in during POST (board clock read before + after)",
    )
    ap.add_argument(
        "--finish",
        metavar="SESSION",
        help="--walk session whose flash read failed: read the flash again, build the session folder, align",
    )
    ap.add_argument(
        "--go-file",
        metavar="PATH",
        help="connect the H10 and hold it, start the board recording only "
        "once this file exists (create it when the wearer is ready)",
    )
    ap.add_argument(
        "--raw",
        metavar="BIN",
        help="--finish: take the recording from this saved flash dump "
        "(captures/flash_raw/*.bin) instead of reading the board",
    )
    ap.add_argument("--pre", type=int, default=30, help="--walk: seconds before the recording (unplug USB here)")
    ap.add_argument("--post", type=int, default=30, help="--walk: seconds after the recording (plug USB back in)")
    a = ap.parse_args()
    if a.analyse:
        analyse(os.path.abspath(a.analyse))
        return
    if a.finish:
        sess = os.path.abspath(a.finish)
        log = _read_csv(os.path.join(sess, "timing", "board_log.csv"))
        started = next((r[2] for r in log if len(r) > 2 and r[2].startswith("REC started")), "")
        hs_path = os.path.join(sess, "timing", "handshake.json")
        hs = json.load(open(hs_path)) if os.path.exists(hs_path) else {}
        print(f"finishing {sess}: {started or '(no REC started line logged - using the last recording)'}")
        if a.raw:
            finish_session(None, sess, started, hs, raw=a.raw)
        else:
            s_, _ = fw2.open_board()
            time.sleep(0.3)
            finish_session(s_, sess, started, hs)
        analyse(sess)
        return
    if a.walk:
        sess = os.path.join(OUT, f"walk_session_{time.strftime('%Y%m%d-%H%M%S')}")
        asyncio.run(record_walk(a, sess))
        analyse(sess)
        return
    cap = os.path.join(OUT, f"pcsync_{time.strftime('%Y%m%d-%H%M%S')}")
    asyncio.run(record(a, cap))
    analyse(cap)


if __name__ == "__main__":
    main()
