"""Live 6-axis IMU plot (BMI270) from the board over USB - like the Arduino Serial Plotter - while the board records.

  python host/imu_live.py                                 IMU only, up to 30 min (close the window to stop)
  python host/imu_live.py --seconds 240 --sensors all     the usual 4 min radar + PPG + IMU recording, IMU shown live
  then:  python host/fw2.py dump                          read the recording back from the flash (as after fw2.py start)

This starts the recording itself (CMD_REC_START, like fw2.py start --no-dump): only one program can have the COM port
open, so fw2.py and this view cannot run at the same time. Everything goes to the NAND flash (appended, nothing is
overwritten) whether or not the PC keeps up; only the USB copy can drop packets. Closing the window before the end
stops the recording early (the data so far is kept). Scales: app_config.h APP_IMU_ACC_RANGE 1 = +-4 g,
APP_IMU_GYR_RANGE 2 = +-500 dps.

With radar on, the board sends ~0.7 MB/s, so the port is read in a background thread (as fw2.py pump does); the
plot only draws. The title shows the IMU rate received here and the board's USB drop counters (heartbeat).
"""

import argparse
import os
import struct
import sys
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fyp_proto as fp  # noqa: E402

# ---- command line, scales and shared state

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=int, default=1800, help="recording length (max 1800)")
ap.add_argument("--sensors", default="imu", help="imu (default), all, ppg+imu, radar+ppg+imu ...")
a = ap.parse_args()

WINDOW = 1000  # samples shown (5 s at 200 Hz)
ACC_LSB_G = 32768 / 4  # LSB per g at +-4 g (must match APP_IMU_ACC_RANGE)
GYR_LSB_DPS = 32768 / 500  # LSB per deg/s at +-500 dps (must match APP_IMU_GYR_RANGE)
LABELS = ["acc X", "acc Y", "acc Z", "gyr X", "gyr Y", "gyr Z"]

buf = [deque([0.0] * WINDOW, maxlen=WINDOW) for _ in range(6)]
lock = threading.Lock()
st = {"recording": True, "status": "starting ...", "n_imu": 0, "drop_imu": 0, "drop_radar": 0, "run": True}

s, p = fp.open_port(), fp.Parser()
s.timeout = 0.02
if hasattr(s, "set_buffer_size"):
    s.set_buffer_size(rx_size=1 << 20)  # Windows: bigger driver buffer for the radar traffic


# ---- USB reader thread


def reader():
    """Read and parse the USB stream until st["run"] is cleared (runs in a background thread).

    IMU packets are scaled to g and deg/s and appended to the plot buffers; heartbeats update the board's USB drop
    counters; recording log lines are printed and update the recording status shown in the title.
    """
    while st["run"]:
        for typ, _seq, _t, pl in p.feed(s.read(1 << 16)):
            if typ == 5:  # PKT_IMU
                _hdr, d = fp.parse_imu(pl)
                with lock:
                    for i in range(6):
                        buf[i].append(d[i] / (ACC_LSB_G if i < 3 else GYR_LSB_DPS))
                st["n_imu"] += 1
            elif typ == 1:  # heartbeat: USB drop counters (ring full on the board)
                # f[6 + type]: hb_payload_t's dropped counter for that packet type (3 = radar, 5 = imu)
                f = fp.HB.unpack_from(pl)
                st["drop_radar"], st["drop_imu"] = f[6 + 3], f[6 + 5]
            elif typ == 2:  # log line: recording start / refusal / end / errors
                line = pl.decode(errors="replace")
                if line.startswith(("REC", "RADAR started", "PPG started", "IMU", "PPG config", "FAULT")):
                    print(line, flush=True)
                if line.startswith("REC refused"):
                    st.update(recording=False, status="REFUSED - see console")
                elif line.startswith("REC started"):
                    st["status"] = "RECORDING"
                elif line.startswith("REC stopped"):
                    st.update(recording=False, status="FINISHED - close, then: python host/fw2.py dump")
                    print("recording finished - close the window, then run: python host/fw2.py dump", flush=True)


# ---- start the recording, then the plot

s.read(1 << 20)  # drop the backlog
s.write(fp.make_cmd(fp.CMD_REC_START, struct.pack("<II", a.seconds, fp.rec_sensor_mask(a.sensors))))
threading.Thread(target=reader, daemon=True).start()

fig, (ax_a, ax_g) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
lines = [ax_a.plot(range(WINDOW), buf[i], label=LABELS[i])[0] for i in range(3)] + [
    ax_g.plot(range(WINDOW), buf[i], label=LABELS[i])[0] for i in range(3, 6)
]
ax_a.set_ylabel("acceleration (g)")
ax_g.set_ylabel("angular rate (deg/s)")
ax_g.set_xlabel(f"last {WINDOW} samples")
for ax in (ax_a, ax_g):
    ax.legend(loc="upper left")
    ax.grid(alpha=0.3)
title = fig.suptitle("")
rate = {"t": time.time(), "n": 0, "hz": 0.0}


def update(_):
    """Animation callback: redraw the six traces and the title (status, received IMU rate, USB drops, last values).

    Returns:
        The line artists, for FuncAnimation.
    """
    now = time.time()
    if now - rate["t"] >= 1.0:
        rate.update(hz=(st["n_imu"] - rate["n"]) / (now - rate["t"]), t=now, n=st["n_imu"])
    with lock:
        snap = [list(b) for b in buf]
    for ln, b in zip(lines, snap):
        ln.set_ydata(b)
    for ax in (ax_a, ax_g):
        ax.relim()
        ax.autoscale_view(scalex=False)
    title.set_text(
        f"{st['status']}   IMU {rate['hz']:.0f} Hz received   USB dropped: imu {st['drop_imu']}, "
        f"radar {st['drop_radar']}\n" + "  ".join(f"{n} {b[-1]:+.2f}" for n, b in zip(LABELS, snap))
    )
    return lines


anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
try:
    plt.show()
finally:
    st["run"] = False
    time.sleep(0.1)
    if st["recording"]:
        print("window closed early - stopping the recording (data so far is kept in the flash)")
        s.write(fp.make_cmd(fp.CMD_REC_STOP))
    s.close()
