#!/usr/bin/env python3
"""Live placement view for the BGT60TR13C (numpy + Python standard library; the page runs in your browser).

Wear the radar and watch the pulse score and the pulse angle update every half second. Move it, mark each
candidate position, and record the best one. This is a device check, not study data: ethics approval
comes before any study recording.

Sources
  eval kit (default)  The Infineon BGT60TR13C evaluation kit over USB, through Infineon's Radar SDK for
                      Python (ifxradarsdk, from the Radar Development Kit installer). Close Radar Fusion GUI first.
  --replay CAPTURE    A recorded capture played back in real time, to try the page without hardware: ours,
                      a Radar Fusion GUI recording, or one recorded here.

Every half second the tool analyses the last --win seconds (default 12) the same way as beamform_test.py:
  * pulse-band SNR per antenna and range bin, and the max-SNR beam (cross-validated);
  * the pulse-band angle on pair A (RX1-RX3) and pair B (RX2-RX3), with its coherence;
  * the paper's raw angle;
  * the beam's pulse waveform and heart rate (in LSB, with no circle fit: over a 12-s window the um scale
    is not stable);
  * the chirp-noise diagnostics.
Recordings are saved in our capture format under captures/, so beamform_test.py can analyse them offline.

Usage (from firmware_v2):
  python host/beamform_live.py                    eval kit with our board's radar settings (--preset board)
  python host/beamform_live.py --preset gui       eval kit with the Radar Fusion GUI settings (IF 23 dB, high-pass 80 kHz)
  python host/beamform_live.py --stream           our PCB live over USB (firmware_v2 2.3.0+), nothing written to its flash
  python host/beamform_live.py --check            eval kit: SDK, board and frame-rate check, no page
  python host/beamform_live.py --find-sdk         show where the Radar SDK wheel is, after the Radar Development Kit install
  python host/beamform_live.py --replay CAPTURE   replay a capture in real time
  python host/beamform_live.py --selftest         synthetic check of the analysis, recording, eval-kit reader and web server
The page opens at http://127.0.0.1:8765 and is reachable from this computer only. Procedure: docs/beamforming_test.md.
"""

import argparse
import collections
import csv
import datetime
import io
import json
import math
import os
import re
import shutil
import struct
import sys
import sysconfig
import tempfile
import threading
import time
import urllib.error
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

HOST = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HOST)
import beamform_test as bt  # noqa: E402  (same folder)

CAPTURES = os.path.join(bt.FW2, "captures")
LIVE_OUT = os.path.join(CAPTURES, "beamform_live")
PAGE_FILE = os.path.join(HOST, "beamform_live.html")
CAL_EVALKIT = os.path.join(HOST, "beamform_cal_evalkit.json")
PORT = 8765
MIN_S = 6.0  # seconds of data before the first score
HISTORY = 1200  # analysis results kept (10 min at 2 per second)

# Radar settings (the keys of config.json's fmcw_single_shape).
#   board: firmware_v2 (src/app_config.h and our captures' config.json).
#   gui:   the Radar Fusion GUI recording of 2026-12-12 (Documents/RadarFusionGUI/BGT60TR13C/mathu_static...).
# Both use the same chirp (58-63.5 GHz, 256 samples at 2 MHz) and 200 frames/s x 4 chirps.
# They differ in IF gain, high-pass cutoff and chirp spacing.
PRESETS = {
    "board": {
        "start_frequency_Hz": 58e9,
        "end_frequency_Hz": 63.5e9,
        "sample_rate_Hz": 2e6,
        "num_samples_per_chirp": 256,
        "num_chirps_per_frame": 4,
        "chirp_repetition_time_s": 0.000999725,
        "frame_repetition_time_s": 0.005,
        "if_gain_dB": 18,
        "hp_cutoff_Hz": 20000,
        "aaf_cutoff_Hz": 500000,
        "tx_power_level": 10,
    },
    "gui": {
        "start_frequency_Hz": 58e9,
        "end_frequency_Hz": 63.5e9,
        "sample_rate_Hz": 2e6,
        "num_samples_per_chirp": 256,
        "num_chirps_per_frame": 4,
        "chirp_repetition_time_s": 0.0005911249900236726,
        "frame_repetition_time_s": 0.005,
        "if_gain_dB": 23,
        "hp_cutoff_Hz": 80000,
        "aaf_cutoff_Hz": 500000,
        "tx_power_level": 10,
    },
}


def now_iso():
    """Return the local time as an ISO 8601 string with UTC offset, to the second."""
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def stamp():
    """Return the local time as YYYYMMDD-HHMMSS (used in session and recording folder names)."""
    return datetime.datetime.now().strftime("%Y%m%d-%H%M%S")


def safe_name(text, default):
    """Turn text into a file-name part of at most 40 characters.

    Each run of characters other than A-Z, a-z, 0-9, '_' and '-' becomes '_', and leading/trailing '_' are removed.

    Args:
        text: The name to clean (None or empty is allowed).
        default: Returned when nothing usable is left.
    """
    s = re.sub(r"[^A-Za-z0-9_-]+", "_", str(text or "").strip()).strip("_")
    return s[:40] or default


# ----------------------------------------------------------------------------------------------- Radar SDK

SDK_PLACES = [
    r"C:\Infineon",
    os.path.expanduser(r"~\Infineon"),
    r"C:\Program Files\Infineon",
    r"C:\Program Files (x86)\Infineon",
    os.path.expanduser(r"~\Downloads"),
    os.path.expanduser(r"~\Documents"),
]


def wheel_fits(path):
    """Return True if the wheel file is built for this computer (win_amd64 on 64-bit Windows) or for any platform."""
    tag = sysconfig.get_platform().replace("-", "_").replace(".", "_")
    name = os.path.basename(path).lower()
    return name.endswith(("-any.whl", f"-{tag}.whl"))


def find_sdk_files(places=None, max_depth=7):
    """Find Radar SDK wheels (ifxradarsdk-*.whl) for this computer, and installers (ifxradarsdk_*.exe).

    Args:
        places: Folders to search (default SDK_PLACES); missing ones are skipped.
        max_depth: Folder depth below each place at which the search stops going deeper. The folders
            RadarFusionGUI, node_modules, .git and captures are never entered.

    Returns:
        (wheels, installers), each a sorted list of paths.
    """
    wheels, installers = set(), set()
    for root in places or SDK_PLACES:
        if not os.path.isdir(root):
            continue
        for dirpath, dirs, files in os.walk(root):
            if dirpath[len(root) :].count(os.sep) >= max_depth:
                dirs[:] = []
            dirs[:] = [d for d in dirs if d.lower() not in ("radarfusiongui", "node_modules", ".git", "captures")]
            for f in files:
                fl = f.lower()
                if fl.startswith("ifxradarsdk") and fl.endswith(".whl") and wheel_fits(f):
                    wheels.add(os.path.join(dirpath, f))
                elif fl.startswith("ifxradarsdk") and fl.endswith(".exe"):
                    installers.add(os.path.join(dirpath, f))
    return sorted(wheels), sorted(installers)


def sdk_help(reason):
    """Return the help text for a missing Radar SDK: the pip command for any wheel found, else what to install."""
    wheels, installers = find_sdk_files()
    lines = [f"The Infineon Radar SDK for Python is not available ({reason}).", ""]
    if wheels:
        lines.append("Radar SDK wheel(s) found - install one into this Python:")
        lines += [f'  "{sys.executable}" -m pip install "{w}"' for w in wheels]
    else:
        lines.append("No ifxradarsdk wheel found.")
        if installers:
            lines.append(
                "Radar Development Kit installer(s) found - run the newest one (you accept Infineon's licence there);"
            )
            lines += [f"  {p}" for p in installers]
            lines.append("then run:  python host/beamform_live.py --find-sdk")
        else:
            lines.append(
                "Download the Radar Development Kit (Radar SDK) from Infineon's website, install it, then run:"
            )
            lines.append("  python host/beamform_live.py --find-sdk")
    lines.append("Without the eval kit you can try the page with:  python host/beamform_live.py --replay CAPTURE")
    return "\n".join(lines)


def import_sdk():
    """Import the classes this tool uses from ifxradarsdk 3.x.

    Returns:
        (DeviceFmcw, FmcwSimpleSequenceConfig, FmcwSequenceChirp, version text); the version is "?" if the SDK
        cannot report it.

    Raises:
        SystemExit: The SDK is not installed (the message is sdk_help's install advice).
    """
    try:
        import ifxradarsdk
        from ifxradarsdk.fmcw import DeviceFmcw
        from ifxradarsdk.fmcw.types import FmcwSequenceChirp, FmcwSimpleSequenceConfig
    except ImportError as e:
        raise SystemExit(sdk_help(str(e)))
    ver = "?"
    for fn in ("get_version_full", "get_version"):
        if hasattr(ifxradarsdk, fn):
            try:
                ver = str(getattr(ifxradarsdk, fn)())
                break
            except Exception:  # noqa: BLE001 - only a label
                pass
    return DeviceFmcw, FmcwSimpleSequenceConfig, FmcwSequenceChirp, ver


def infineon_ports():
    """Serial ports of Infineon USB devices (vendor ID 058B), e.g. the radar baseboard MCU7 on COM6.

    Returns an empty list if pyserial is missing or listing the ports fails.
    """
    try:
        from serial.tools import list_ports

        return [p.device for p in list_ports.comports() if p.vid == 0x058B]
    except Exception:  # noqa: BLE001 - pyserial missing or no ports
        return []


def detect_scale(a):
    """Judge from one frame (the first) how the SDK scales the ADC codes.

    Returns:
        'signed': -1..1, value = 2 code / 4095 - 1. ifxradarsdk 3.6.4 with the kit: its float32 values times
            4095 are exact odd integers (checked 2026-12-12).
        'unit': 0..1, value = code / 4095.
        'codes': already 0..4095 (also any non-float array).
    """
    a = np.asarray(a)
    if not np.issubdtype(a.dtype, np.floating):
        return "codes"
    if float(np.nanmin(a)) < 0.0:
        return "signed"
    return "unit" if float(np.nanmax(a)) <= 1.0 + 1e-6 else "codes"


def to_u16(a, scale):
    """Convert an SDK frame to 12-bit ADC codes (uint16, mid 2048) as in our captures and Radar Fusion GUI recordings.

    Args:
        a: The frame as the SDK returns it.
        scale: detect_scale's answer for this SDK.
    """
    a = np.nan_to_num(np.asarray(a, dtype=np.float64))
    if scale == "signed":
        a = (a + 1.0) * 2047.5
    elif scale == "unit":
        a = a * 4095.0
    return np.clip(np.rint(a), 0, 4095).astype(np.uint16)


class EvalKitSource:
    """The Infineon eval kit through ifxradarsdk (3.x API: DeviceFmcw, simple sequence, get_next_frame).

    Like the other sources: open() returns the info dict the Engine needs, run() pushes frames until stopped,
    close() releases the device.

    Args:
        shape: Radar settings (keys of config.json's fmcw_single_shape, as in PRESETS).
        sdk: import_sdk()'s tuple, or a stand-in (self-test); imported when None.
        timeout_ms: Frame timeout passed to get_next_frame when the SDK accepts it.
        com: Serial port of the kit (e.g. "COM6"); None lets the SDK find it.
    """

    kind = "evalkit"

    def __init__(self, shape, sdk=None, timeout_ms=2000, com=None):
        self.shape = dict(shape)
        self.sdk = sdk or import_sdk()
        self.timeout_ms = timeout_ms
        self.com = com
        self.ctx = self.dev = None
        self.board = {}
        self._kw_timeout = True
        self.first = None
        self.scale = None

    def _call(self, name):
        """Call a no-argument device getter: its result as text (a dict as a dict of texts), '(ErrorType)' if the
        call fails, None if the SDK lacks the getter."""
        f = getattr(self.dev, name, None)
        if f is None:
            return None
        try:
            v = f()
        except Exception as e:  # noqa: BLE001 - information only
            return f"({type(e).__name__})"
        if isinstance(v, dict):
            return {str(k): str(x) for k, x in v.items()}
        return str(getattr(v, "name", v))  # an enum (RadarSensor) by its name

    def _read_back(self):
        """(frame, chirp) repetition times in s that the kit really uses (its timers are quantised), or None."""
        try:
            sim = self.dev.get_simple_sequence_config(self.dev.get_acquisition_sequence())
            return float(sim.frame_repetition_time_s), float(sim.chirp_repetition_time_s)
        except Exception:  # noqa: BLE001 - keep the requested values
            return None

    def open(self):
        """Open the kit, apply the radar settings and read the first frame.

        Returns:
            The source info dict: fs (frames/s), chirps, samples, f0 and f1 (Hz), shape (settings, with the
            timing the kit reports), kind, desc (text for the page) and meta (written into recordings).

        Raises:
            SystemExit: The kit cannot be opened, refuses the settings, sends no frame, or does not send 3 RX
                channels.
        """
        DeviceFmcw, Cfg, Chirp, ver = self.sdk
        try:
            self.ctx = DeviceFmcw(port=self.com) if self.com else DeviceFmcw()
        except Exception as e:
            err = e
            # The SDK's own search once found nothing while the kit sat on COM6 (2026-12-12), and opening COM6
            # by name then worked. So try the Infineon USB serial ports (VID 058B) by name.
            for port in ([] if self.com else infineon_ports()):
                try:
                    self.ctx = DeviceFmcw(port=port)
                    self.com = port
                    break
                except Exception as e2:  # noqa: BLE001 - next port
                    err = e2
            if self.ctx is None:
                raise SystemExit(
                    f"could not open the eval kit ({type(err).__name__}: {err}).\n"
                    "Check: kit plugged in, Radar Fusion GUI closed, nothing else using the port; "
                    "or name the port: --com COM6"
                )
        self.dev = self.ctx.__enter__() if hasattr(self.ctx, "__enter__") else self.ctx
        self.board = {
            "sdk_version": ver,
            "sensor": self._call("get_sensor_type"),
            "board_uuid": self._call("get_board_uuid"),
            "firmware": self._call("get_firmware_information"),
        }
        s = self.shape
        try:
            chirp = Chirp(
                start_frequency_Hz=float(s["start_frequency_Hz"]),
                end_frequency_Hz=float(s["end_frequency_Hz"]),
                sample_rate_Hz=float(s["sample_rate_Hz"]),
                num_samples=int(s["num_samples_per_chirp"]),
                rx_mask=7,
                tx_mask=1,
                tx_power_level=int(s["tx_power_level"]),
                lp_cutoff_Hz=int(s["aaf_cutoff_Hz"]),
                hp_cutoff_Hz=int(s["hp_cutoff_Hz"]),
                if_gain_dB=int(s["if_gain_dB"]),
            )
            cfg = Cfg(
                frame_repetition_time_s=float(s["frame_repetition_time_s"]),
                chirp_repetition_time_s=float(s["chirp_repetition_time_s"]),
                num_chirps=int(s["num_chirps_per_frame"]),
                tdm_mimo=False,
                chirp=chirp,
            )
            self.dev.set_acquisition_sequence(self.dev.create_simple_sequence(cfg))
            if hasattr(self.dev, "start_acquisition"):
                self.dev.start_acquisition()  # no effect if get_next_frame already started it
        except Exception as e:
            self.close()
            raise SystemExit(
                f"the eval kit refused the radar settings ({type(e).__name__}: {e}).\n"
                "Try --preset gui, or a shorter chirp spacing (--prt 0.0009) or a longer frame (--frame-ms 6)."
            )
        try:
            self.first = self.read()
        except Exception as e:
            self.close()
            raise SystemExit(f"no frame from the eval kit ({type(e).__name__}: {e})")
        if self.first.shape[0] != 3:
            self.close()
            raise SystemExit(f"the eval kit sent {self.first.shape[0]} RX channels; this tool needs RX1-RX3")
        sh = dict(
            s,
            rx_antennas=[1, 2, 3],
            tx_antennas=[1],
            mimo_mode="off",
            num_chirps_per_frame=int(self.first.shape[1]),
            num_samples_per_chirp=int(self.first.shape[2]),
        )
        rb = self._read_back()
        if rb and rb[0] > 0 and rb[1] > 0:
            sh.update(frame_repetition_time_s=rb[0], chirp_repetition_time_s=rb[1])
        self.shape = sh
        return {
            "fs": 1.0 / float(sh["frame_repetition_time_s"]),
            "chirps": int(self.first.shape[1]),
            "samples": int(self.first.shape[2]),
            "f0": float(s["start_frequency_Hz"]),
            "f1": float(s["end_frequency_Hz"]),
            "shape": sh,
            "kind": self.kind,
            "desc": f"Infineon eval kit ({self.board.get('sensor') or 'BGT60TR13C'}"
            f"{', ' + self.com if self.com else ''}), SDK {ver}",
            "meta": {
                "sdk_version": ver,
                "firmware_version": str(self.board.get("firmware")),
                "uuid": str(self.board.get("board_uuid")),
            },
        }

    def read(self):
        """Read one frame as 12-bit ADC codes, shape (rx, chirps, samples).

        Falls back to get_next_frame() without timeout_ms if the SDK does not accept the keyword.
        """
        if self._kw_timeout:
            try:
                fc = self.dev.get_next_frame(timeout_ms=self.timeout_ms)
            except TypeError:
                self._kw_timeout = False
                fc = self.dev.get_next_frame()
        else:
            fc = self.dev.get_next_frame()
        if isinstance(fc, (list, tuple)):
            fc = fc[0]
        if self.scale is None:
            self.scale = detect_scale(fc)
        a = to_u16(fc, self.scale)
        if a.ndim == 2:  # one chirp per frame may come as (rx, samples)
            a = a[:, None, :]
        return a

    def restart(self):
        """Stop and start the acquisition again (best effort, after lost frames)."""
        for name in ("stop_acquisition", "start_acquisition"):
            f = getattr(self.dev, name, None)
            if f:
                try:
                    f()
                except Exception:  # noqa: BLE001 - best effort after lost frames
                    pass

    def run(self, push, gap, stop):
        """Push frames until stop is set, starting with the frame read by open().

        Args:
            push: Called with frames of shape (k, 3, chirps, samples).
            gap: Called with a message when frames were lost: a FIFO overflow (then the acquisition is restarted)
                or a timeout.
            stop: threading.Event that ends the loop.

        Raises:
            Exception: Any other read error is re-raised.
        """
        if self.first is not None:
            push(self.first[None])
            self.first = None
        while not stop.is_set():
            try:
                a = self.read()
            except Exception as e:  # noqa: BLE001 - classified below
                text = (type(e).__name__ + " " + str(e)).lower()
                if "overflow" in text:
                    gap(f"frames lost ({type(e).__name__}): the PC did not keep up")
                    self.restart()
                    continue
                if "timeout" in text:
                    gap("no frame for 2 s")
                    continue
                raise
            push(a[None])

    def close(self):
        """Close the device (errors are ignored); safe to call twice."""
        ctx, self.ctx, self.dev = self.ctx, None, None
        if ctx is not None and hasattr(ctx, "__exit__"):
            try:
                ctx.__exit__(None, None, None)
            except Exception:  # noqa: BLE001 - closing anyway
                pass

    def check(self, seconds=3.0):
        """Open, configure, read for a few seconds, and print the frame rate, lost frames and the data range.

        Args:
            seconds: How long to read.

        Returns:
            0 if no frames were lost, the frame rate is over 90 % of the set rate and the codes stay within
            51..4044, else 1.
        """
        info = self.open()
        print(f"Radar SDK {self.board['sdk_version']}; sensor {self.board['sensor']}; board {self.board['board_uuid']}")
        print(f"firmware: {self.board['firmware']}")
        s = self.shape
        print(
            f"settings: {s['num_chirps_per_frame']} chirps x {s['num_samples_per_chirp']} samples, chirp every "
            f"{1e3 * s['chirp_repetition_time_s']:.4f} ms, frame {1e3 * s['frame_repetition_time_s']:.4f} ms (as the kit "
            f"reports them), IF gain {s['if_gain_dB']} dB, high-pass {s['hp_cutoff_Hz'] / 1e3:g} kHz, "
            f"TX power {s['tx_power_level']}; SDK data scale: {self.scale}"
        )
        n, lost, t0 = 1, 0, time.perf_counter()
        lo, hi, mean = int(self.first.min()), int(self.first.max()), self.first.reshape(3, -1).mean(axis=1)
        try:
            while time.perf_counter() - t0 < seconds:
                try:
                    a = self.read()
                except Exception as e:  # noqa: BLE001
                    if "overflow" in (type(e).__name__ + str(e)).lower():
                        lost += 1
                        self.restart()
                        continue
                    raise
                n += 1
                lo, hi = min(lo, int(a.min())), max(hi, int(a.max()))
            dt = time.perf_counter() - t0
        finally:
            self.close()
        print(f"frames: {n} in {dt:.2f} s = {n / dt:.1f} frames/s (set {info['fs']:.1f}); overflow events {lost}")
        print(f"ADC codes {lo}..{hi} (12-bit, mid 2048); mean per RX " + " / ".join(f"{v:.0f}" for v in mean))
        ok = lost == 0 and n / dt > 0.9 * info["fs"] and 50 < lo and hi < 4045
        print("check: OK" if ok else "check: look at the numbers above (frame rate, lost frames, clipping)")
        return 0 if ok else 1


# ----------------------------------------------------------------------------------------------- replay and board


class ReplaySource:
    """A recorded capture played back at its own frame rate (times --speed); it loops at the end.

    Args:
        path: Capture folder (anything beamform_test.find_captures accepts).
        speed: Playback speed factor.
    """

    kind = "replay"

    def __init__(self, path, speed=1.0):
        self.cap = bt.Capture(bt.find_captures([path])[0])
        self.speed = float(speed)
        rd = os.path.join(self.cap.path, "RadarIfxAvian_00")
        with open(os.path.join(rd, "config.json")) as fh:
            self.shape = json.load(fh)["device_config"]["fmcw_single_shape"]
        self.meta = {}
        for p in (os.path.join(rd, "meta.json"), os.path.join(self.cap.path, "meta.json")):
            try:
                with open(p) as fh:
                    self.meta.update(json.load(fh))
            except (OSError, ValueError):
                pass

    def from_board(self):
        """Return True if the capture came from our board (it selects the default calibration file).

        Our board writes radar_timestamps_us.npy and 'fyp' in the meta; the eval kit (GUI or here) does not.
        Recordings made here also have radar_timestamps_us.npy, but their meta has a 'source' key.
        """
        return "fyp" in str(self.meta.get("sdk_version", "")).lower() or (
            os.path.exists(os.path.join(self.cap.path, "radar_timestamps_us.npy")) and "source" not in self.meta
        )

    def open(self):
        """Return the source info dict for the capture (see EvalKitSource.open)."""
        c = self.cap
        fs = 1.0 / c.frame_s
        return {
            "fs": fs,
            "chirps": c.n_chirps,
            "samples": c.n_samples,
            "f0": c.f0,
            "f1": c.f1,
            "shape": dict(self.shape),
            "kind": self.kind,
            "desc": f"replay of {c.label} ({c.n_frames / fs:.0f} s, looped"
            + (f", {self.speed:g}x speed)" if self.speed != 1 else ")"),
            "meta": {"replay_of": c.path},
        }

    def run(self, push, gap, stop):
        """Push the capture's frames in real time (times speed), up to 100 at a time, until stop is set.

        Each restart from the beginning is reported through gap, so the analysis window starts again.
        """
        c = self.cap
        rate = c.n_frames and (1.0 / c.frame_s) * self.speed
        i, sent, t0 = 0, 0, time.perf_counter()
        while not stop.is_set():
            due = int((time.perf_counter() - t0) * rate) - sent
            if due <= 0:
                time.sleep(0.005)
                continue
            k = min(due, c.n_frames - i, 100)
            push(np.asarray(c.radar[i : i + k]))
            sent += k
            i += k
            if i >= c.n_frames:
                i = 0
                gap("replay restarted from the beginning")

    def close(self):
        """Nothing to release."""
        pass


class BoardLoopSource:
    """Our PCB (firmware_v2) in near-live mode. The firmware has no live radar stream over USB, so this repeats:
    record `seconds` of radar to the board's flash, read just that recording back over USB, then play it into the
    page at real speed while the board records the next one. The page therefore runs one cycle behind (about
    seconds + read-back time). Nothing is erased: the recordings stay on the flash ('fw2.py collect' saves them).

    Args:
        seconds: Length of each radar recording.
    """

    kind = "board"

    def __init__(self, seconds=12):
        import fyp_proto as fp
        import fw2

        self.fp, self.fw2 = fp, fw2
        self.seconds = int(seconds)
        self.s = self.p = None
        self.cycle = 0

    def _logs(self, cmd, until, timeout=5.0, payload=b""):
        """Send a command and collect the board's log lines until one starts with `until` (or timeout s pass)."""
        self.s.write(self.fp.make_cmd(cmd, payload))
        lines, t_end = [], time.time() + timeout
        while time.time() < t_end:
            for typ, seq, ts, pl in self.p.feed(self.s.read(1 << 20)):
                if typ == 2:
                    line = pl.decode(errors="replace")
                    lines.append(line)
                    if line.startswith(until):
                        return lines
        return lines

    def open(self):
        """Find the board, check it is idle in PC mode, and read its radar settings from the INFO log.

        Returns:
            The source info dict (see EvalKitSource.open).

        Raises:
            SystemExit: Board not found, busy, or not recording RX1-RX3.
        """
        import capture_lib
        import bgt60_config as bc

        port, _ = self.fp.find_port()
        self.port = port
        if not port:
            raise SystemExit("board not found (USB 0483:5740): is firmware_v2 running and USB-C connected?")
        self.s, self.p = self.fp.open_port(port), self.fp.Parser()
        time.sleep(0.3)
        self.fw2.pump(self.s, self.p, None, 0.3, show=())  # drop the backlog
        st = self._logs(self.fp.CMD_STATUS, "REC state")
        mode = next((l for l in st if l.startswith("STATUS mode")), "")
        idle = next((l for l in st if l.startswith("STATUS idle")), None)
        if "mode=pc" not in mode or idle is None:
            raise SystemExit(f"board busy (not idle in PC mode): {mode} - run 'python host/fw2.py stop' first")
        info = self._logs(self.fp.CMD_INFO, "INFO bootloader")
        cfg = capture_lib.radar_cfg_from_log(info)
        _, ach = bc.generate(cfg, miso_hs=True)
        app = next((l for l in info if l.startswith("APP ") and " build " in l), "")
        self.version = "INFO " + (" ".join(app.split()[1:3]) if app else "firmware_v2")
        shape = {
            "start_frequency_Hz": ach["start_frequency_Hz"],
            "end_frequency_Hz": ach["end_frequency_Hz"],
            "sample_rate_Hz": ach["sample_rate_Hz"],
            "num_samples_per_chirp": cfg["num_samples_per_chirp"],
            "num_chirps_per_frame": cfg["num_chirps_per_frame"],
            "chirp_repetition_time_s": ach["chirp_repetition_time_s"],
            "frame_repetition_time_s": ach["frame_repetition_time_s"],
            "if_gain_dB": ach["if_gain_dB"],
            "hp_cutoff_Hz": cfg["hp_cutoff_Hz"],
            "aaf_cutoff_Hz": cfg["aaf_cutoff_Hz"],
            "tx_power_level": cfg["tx_power_level"],
            "rx_antennas": cfg["rx_antennas"],
            "tx_antennas": cfg["tx_antennas"],
            "mimo_mode": "off",
        }
        if cfg["rx_antennas"] != [1, 2, 3]:
            raise SystemExit(f"the board records RX {cfg['rx_antennas']}; the live view needs RX1-RX3")
        self.shape = shape
        fs = 1.0 / ach["frame_repetition_time_s"]
        return {
            "fs": fs,
            "chirps": cfg["num_chirps_per_frame"],
            "samples": cfg["num_samples_per_chirp"],
            "f0": ach["start_frequency_Hz"],
            "f1": ach["end_frequency_Hz"],
            "shape": dict(shape),
            "kind": self.kind,
            "desc": f"our board ({port}, {self.version.replace('INFO ', '')}), near-live: {self.seconds}-s radar "
            f"recordings read back from the flash, shown one cycle late",
            "meta": {"source": "firmware_v2 flash, near-live loop", "firmware": self.version},
        }

    def _record_one(self, stop):
        """Start a radar-only recording, wait for it to stop, and read it back from the flash.

        If stop is set while waiting, the recording is stopped early.

        Returns:
            (frames as uint16, shape (n, rx, chirps, samples); report text).

        Raises:
            SystemExit: The board refused or did not report the recording, the read-back failed, or it holds no
                radar frames.
        """
        fp, fw2 = self.fp, self.fw2
        lines = self._logs(
            fp.CMD_REC_START, ("REC duration", "REC refused"), 10, struct.pack("<II", self.seconds, fp.REC_RADAR)
        )
        refused = next((l for l in lines if l.startswith("REC refused")), None)
        if refused:
            raise SystemExit(refused)
        started = next((l for l in lines if l.startswith("REC started")), "")
        m = re.search(r"at block (\d+)", started)
        if not m:
            raise SystemExit("no 'REC started ... at block' line from the board")
        block = int(m.group(1))
        t_end = time.time() + self.seconds + 30
        done = False
        while not done and time.time() < t_end:
            if stop.is_set():
                self.s.write(fp.make_cmd(fp.CMD_REC_STOP))
            for typ, seq, ts, pl in self.p.feed(self.s.read(1 << 20)):
                if typ == 2 and pl.decode(errors="replace").startswith("REC stopped"):
                    done = True
        if not done:
            raise SystemExit("the board did not report 'REC stopped'")
        t0 = time.time()
        pages, _, dumped, order = fw2.dump_range(self.s, self.p, block * 64, 0, quiet=True)
        if dumped is None:
            raise SystemExit("read-back did not complete")
        order.sort()
        for i in range(len(order) - 1):  # pages lost on the USB link: request them again
            if order[i + 1][0] - order[i][0] > 1:
                more, _, _, _ = fw2.dump_range(
                    self.s, self.p, order[i][1] + 1, order[i + 1][0] - order[i][0] - 1, quiet=True
                )
                pages.update(more)
        stream = b"".join(pages[k] for k in sorted(pages))
        pk = fp.Parser().feed(stream)
        i0 = max((i for i, x in enumerate(pk) if x[0] == 2 and x[3].startswith(b"REC started")), default=None)
        if i0 is None:
            raise SystemExit("recording not found in the read-back")
        frames, idx = [], []
        for typ, seq, ts, pl in pk[i0:]:
            if typ == 3:
                h, _, raw = fp.parse_radar(pl)
                frames.append(fp.deinterleave(raw, h["n_samples"], h["n_chirps"], bin(h["rx_mask"]).count("1")))
                idx.append(h["frame_idx"])
        if not frames:
            raise SystemExit("no radar frames in the recording")
        lost = int(np.sum(np.diff(idx) - 1)) if len(idx) > 1 else 0
        rep = (
            f"board recording {self.cycle}: {len(frames)} frames "
            f"({len(frames) * self.shape['frame_repetition_time_s']:.1f} s), "
            f"read back in {time.time() - t0:.1f} s" + (f", {lost} frames lost" if lost else "")
        )
        return np.stack(frames).astype(np.uint16), rep

    def run(self, push, gap, stop):
        """Record, read back and play in a loop until stop is set.

        The first recording is only collected; after that, each cycle plays the previous recording into push at
        real speed (its report goes to gap, which restarts the analysis window) while the board records the next.

        Raises:
            SystemExit: A recording failed.
        """
        pending = None
        while not stop.is_set():
            self.cycle += 1
            if pending is None:
                frames, rep = self._record_one(stop)
            else:
                box = {}

                def rec_next():
                    """Record the next cycle; keep the result or the exception in box."""
                    try:
                        box["r"] = self._record_one(stop)
                    except (Exception, SystemExit) as e:  # noqa: BLE001 - reported below
                        box["e"] = e

                th = threading.Thread(target=rec_next, daemon=True)
                th.start()  # the board records the next one meanwhile
                frames0, rep0 = pending
                gap(rep0)
                fs = 1.0 / self.shape["frame_repetition_time_s"]
                t0, sent = time.perf_counter(), 0
                while sent < len(frames0) and not stop.is_set():
                    due = min(len(frames0), int((time.perf_counter() - t0) * fs)) - sent
                    if due <= 0:
                        time.sleep(0.01)
                        continue
                    push(frames0[sent : sent + due])
                    sent += due
                th.join()
                if "r" not in box:
                    raise SystemExit(f"board recording failed: {box.get('e')}")
                frames, rep = box["r"]
            pending = (frames, rep)
            print("   " + rep, flush=True)

    def close(self):
        """Send CMD_REC_STOP and close the port (errors are ignored)."""
        if self.s is not None:
            try:
                self.s.write(self.fp.make_cmd(self.fp.CMD_REC_STOP))
                self.s.close()
            except Exception:  # noqa: BLE001
                pass


class BoardStreamSource(BoardLoopSource):
    """Our PCB live (firmware_v2 2.3.0+, CMD_STREAM): radar frames go straight over USB to the PC, nothing is written
    to the board's flash. The firmware sends 1 of the 4 chirps of each frame (APP_STREAM_CHIRPS) so the stream fits
    full-speed USB; the radar itself runs the normal recording settings. The firmware stops the stream (radar off)
    on CMD_STREAM 0, on 'stop', or when this program closes the port."""

    kind = "board-stream"
    CMD_STREAM = 0x4C

    def __init__(self):
        super().__init__(seconds=0)
        self.streaming = False

    def open(self):
        """Open as BoardLoopSource, require firmware_v2 2.3.0+, and describe the frames as 1 chirp each.

        Raises:
            SystemExit: As BoardLoopSource.open, or the firmware is older than 2.3.0.
        """
        info = super().open()
        v = re.search(r"(\d+)\.(\d+)\.(\d+)", self.version)
        if v is None or tuple(int(x) for x in v.groups()) < (2, 3, 0):
            raise SystemExit(
                f"{self.version}: the live stream needs firmware_v2 2.3.0 or newer (flash build/fw_v2.bin)"
            )
        self.chirps_chip = info["chirps"]
        info["chirps"] = 1  # frames arrive with 1 chirp
        info["shape"]["num_chirps_per_frame"] = 1
        info["desc"] = (
            f"our board ({self.port}, {self.version.replace('INFO ', '')}), "
            f"live over USB: 1 of {self.chirps_chip} chirps per frame, nothing written to the flash"
        )
        info["meta"] = {
            "source": "firmware_v2 live USB stream (CMD_STREAM), 1 chirp per frame",
            "firmware": self.version,
            "chip_chirps_per_frame": self.chirps_chip,
        }
        return info

    def run(self, push, gap, stop):
        """Start the stream (CMD_STREAM 1) and push the radar frames until stop is set.

        A jump in the frame index is reported through gap; board log lines about the stream are printed.

        Raises:
            SystemExit: The board did not start the stream, stopped it, or sent no radar frames for 3 s.
        """
        fp = self.fp
        lines = self._logs(
            self.CMD_STREAM,
            ("STREAM started", "STREAM refused", "STREAM radar failed", "CMD unknown"),
            5,
            struct.pack("<I", 1),
        )
        last = lines[-1] if lines else "no answer"
        if not last.startswith("STREAM started"):
            raise SystemExit(f"board did not start the stream: {last}")
        self.streaming = True
        print("   " + last, flush=True)
        prev, t_last = None, time.time()
        while not stop.is_set():
            batch = []
            for typ, seq, ts, pl in self.p.feed(self.s.read(1 << 16)):
                if typ == 3:
                    h, _, raw = fp.parse_radar(pl)
                    if prev is not None and h["frame_idx"] != prev + 1:
                        if batch:
                            push(np.stack(batch))
                            batch = []
                        gap(f"board stream: {h['frame_idx'] - prev - 1} frame(s) lost")
                    prev = h["frame_idx"]
                    batch.append(fp.deinterleave(raw, h["n_samples"], h["n_chirps"], bin(h["rx_mask"]).count("1")))
                elif typ == 2:
                    line = pl.decode(errors="replace")
                    if line.startswith(("STREAM", "RADAR stopped", "REC", "APP")):
                        print("   board: " + line, flush=True)
                    if line.startswith("STREAM stopped"):
                        self.streaming = False
                        raise SystemExit(f"board stopped the stream: {line}")
            if batch:
                push(np.stack(batch).astype(np.uint16))
                t_last = time.time()
            elif time.time() - t_last > 3.0:
                raise SystemExit("no radar frames from the board for 3 s")

    def close(self):
        """Send CMD_STREAM 0 (stop the stream) and close the port (errors are ignored)."""
        if self.s is not None:
            try:
                self.s.write(self.fp.make_cmd(self.CMD_STREAM, struct.pack("<I", 0)))
                time.sleep(0.2)
                self.s.close()
            except Exception:  # noqa: BLE001
                pass


# ----------------------------------------------------------------------------------------------- Polar H10 reference

H10_TOL = 5.0  # bpm: radar and H10 heart rate agree within this (same 12-s window)


class H10Live:
    """Polar H10 heart rate and R-R intervals over Bluetooth in a background thread, as the reference for the placement
    page (--h10).

    Heart rate and R-R intervals come from the standard heart-rate service, which needs no pairing. With ecg=True
    (the default) the ECG stream is also started through h10_logger's connection, which pairs as for ECG/ACC
    in h10_logger.py; if the H10 refuses the ECG start, it continues with HR only. Reconnects by itself; every
    R-R interval is appended to h10_rr_<session>.csv (PC time of arrival), and the ECG to h10_ecg_<session>.txt.

    Args:
        name: Part of the strap's Bluetooth name to look for.
        address: Bluetooth address to connect to instead of searching by name.
        csv_path: R-R log file (h10_rr_*.csv); None writes no files.
        ecg: Also stream the ECG.
    """

    def __init__(self, name="Polar H10", address=None, csv_path=None, ecg=True):
        self.name, self.address, self.csv_path, self.want_ecg = name, address, csv_path, ecg
        self.lock = threading.Lock()
        self.rr = collections.deque(maxlen=2000)  # (PC time of arrival, R-R ms)
        self.ecg = collections.deque(maxlen=130 * 20)  # (PC time, uV), 130 Hz
        self.ecg_on = False
        self.offset = None  # PC time - H10 sensor time (s), fastest delivery
        self.hr = None
        self.connected = False
        self.status = "starting"
        self.stop_ev = threading.Event()

    def start(self):
        """Start the background thread and return self."""
        threading.Thread(target=self._thread, daemon=True).start()
        return self

    def _thread(self):
        """Thread body: run the asyncio loop; if it ends, the reason becomes the status."""
        import asyncio

        try:
            asyncio.run(self._run())
        except BaseException as e:  # noqa: BLE001 - shown on the page
            self.status = f"H10 stopped: {type(e).__name__}: {e}"
            self.connected = False

    async def _run(self):
        """Find, connect and stream (retrying every 3 s) until stop_ev is set; then close the log files."""
        import asyncio
        import h10_logger as hl

        fh = None
        if self.csv_path:
            os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
            fh = open(self.csv_path, "a", newline="\n")
            fh.write("pc_time_s;hr_bpm;rr_ms\n")

        ecg_file = None
        if self.want_ecg and self.csv_path:
            ecg_file = hl.StreamFile(
                self.csv_path.replace("h10_rr_", "h10_ecg_").replace(".csv", ".txt"),
                "Phone timestamp;sensor timestamp [ns];ecg [uV]",
                hl.ECG_FS,
            )

        def on_pmd(_, d):
            """PMD data callback: store ECG samples on the PC time axis and append them to the ECG file."""
            mtype, ts, samples = hl.parse_pmd(bytes(d))
            if mtype != hl.ECG or not samples:
                return
            t_pc = time.time()
            ts_s = ts / 1e9
            with self.lock:
                off = t_pc - ts_s
                if self.offset is None or off < self.offset or abs(off - self.offset) > 2.0:
                    self.offset = off  # keep the fastest delivery (a jump > 2 s = H10 clock reset)
                n = len(samples)
                for i, v in enumerate(samples):
                    self.ecg.append((ts_s + self.offset - (n - 1 - i) / hl.ECG_FS, v))
            if ecg_file:
                ecg_file.write(hl.now_str(), ts, samples)

        def on_hr(_, d):
            """Heart-rate callback: store the HR and R-R intervals (PC time of arrival) and append them to the CSV."""
            hr, rr = hl.parse_hr(bytes(d))
            t = time.time()
            with self.lock:
                self.hr = hr
                for r in rr:
                    self.rr.append((t, r))
            if fh:
                for r in rr or [None]:
                    fh.write(f"{t:.3f};{hr};{'' if r is None else f'{r:.1f}'}\n")
                fh.flush()

        try:
            while not self.stop_ev.is_set():
                try:
                    self.status = "looking for the H10 (wear it with wet electrodes; phone apps closed)"
                    target = self.address or await hl.find(self.name, 15)
                    async with hl.h10_connection(target, self.want_ecg, lambda _: None, 15) as cl:
                        self.ecg_on = False
                        if self.want_ecg:  # same start sequence as h10_logger.run
                            await asyncio.sleep(2)
                            t_mtu = time.monotonic()
                            while cl.mtu_size <= 23 and time.monotonic() - t_mtu < 5:
                                await asyncio.sleep(0.1)
                            cp = asyncio.Queue()
                            await cl.start_notify(hl.PMD_CP, lambda _, d: cp.put_nowait(bytes(d)))
                            await cl.start_notify(hl.PMD_DATA, on_pmd)
                            await cl.write_gatt_char(hl.PMD_CP, hl.START[hl.ECG], response=True)
                            r = await asyncio.wait_for(cp.get(), 10)
                            self.ecg_on = not (len(r) >= 4 and r[0] == 0xF0 and r[3] != 0)
                        await cl.start_notify(hl.HR_MEAS, on_hr)
                        self.connected = True
                        self.status = f"connected ({getattr(target, 'name', None) or target})" + (
                            "" if self.ecg_on or not self.want_ecg else ", ECG refused: HR only"
                        )
                        print(f"   H10 {self.status}", flush=True)
                        while not self.stop_ev.is_set() and cl.is_connected:
                            await asyncio.sleep(0.5)
                    self.connected = False
                    self.status = "H10 link lost; reconnecting"
                except (Exception, SystemExit) as e:  # noqa: BLE001 - retried
                    self.connected = False
                    self.status = f"H10 not connected ({str(e)[:120]}); retrying"
                await asyncio.sleep(3)
        finally:
            if fh:
                fh.close()
            if ecg_file:
                ecg_file.close()

    def window_hr(self, seconds, now=None):
        """Mean heart rate (bpm) from the R-R intervals that arrived in the last `seconds`.

        Only R-R intervals of 250-2000 ms count; returns None if fewer than 5 are left.
        """
        now = time.time() if now is None else now
        with self.lock:
            rr = [r for t, r in self.rr if now - seconds <= t <= now and 250 <= r <= 2000]
        return 60000.0 / float(np.mean(rr)) if len(rr) >= 5 else None

    def ecg_segment(self, t_end, seconds):
        """ECG of the `seconds` before t_end (PC time) as {"t": s relative to t_end, "uv": uV}, None if under 20
        samples."""
        with self.lock:
            pts = [(t - t_end, v) for t, v in self.ecg if t_end - seconds <= t <= t_end]
        if len(pts) < 20:
            return None
        t, v = zip(*pts)
        return {"t": list(t), "uv": list(v)}

    def state(self):
        """H10 status for the page: connection, status text, strap HR, 12-s R-R heart rate, ECG on."""
        hr_12s = self.window_hr(12.0)  # takes the lock itself, so call it before taking the lock (not re-entrant)
        with self.lock:
            return {
                "connected": self.connected,
                "status": self.status,
                "hr_strap": self.hr,
                "hr_12s": hr_12s,
                "ecg_on": self.ecg_on,
            }


# ----------------------------------------------------------------------------------------------- ring buffers


def ring_put(buf, total, data):
    """Write data at position `total` of the ring buffer buf (wraps); only the last len(buf) items are kept."""
    n, k = len(buf), len(data)
    if k > n:
        data, total, k = data[-n:], total + k - n, n
    a = total % n
    first = min(k, n - a)
    buf[a : a + first] = data[:first]
    if first < k:
        buf[: k - first] = data[first:]


def ring_last(buf, total, k):
    """Copy of the last k items written to the ring buffer, oldest first."""
    return buf[np.arange(total - k, total) % len(buf)]


# Columns of the marks CSV (saved positions), in order.
MARK_FIELDS = (
    "n",
    "label",
    "clock",
    "q_reg",
    "q_hr_bpm",
    "h10_hr_bpm",
    "h10_diff_bpm",
    "q_rx",
    "q_clean",
    "q_why",
    "q_bin",
    "q_p2p_rad",
    "beam_cv_db",
    "best_rx",
    "best_rx_db",
    "best_bin",
    "best_range_cm",
    "pulse_A_deg",
    "pulse_B_deg",
    "coh_A",
    "coh_B",
    "raw_A_deg",
    "raw_B_deg",
    "hr_bpm",
    "p2p_lsb",
    "axis_frac",
    "window_s",
    "calibrated",
)


# ----------------------------------------------------------------------------------------------- basic processing


def butter_bandpass_sos(order, lo, hi, fs):
    """Design a digital Butterworth band-pass as second-order sections.

    The design of scipy.signal.butter(order, [lo, hi], 'bandpass', fs=fs, output='sos') (scipy is not installed
    here): analog prototype, low-pass -> band-pass, bilinear transform with pre-warping.

    Args:
        order: Order of the low-pass prototype (the band-pass has 2 * order poles).
        lo: Lower band edge, Hz.
        hi: Upper band edge, Hz.
        fs: Sample rate, Hz.

    Returns:
        (order, 6) second-order sections [b0 b1 b2 1 a1 a2], unit gain at the centre frequency.

    Raises:
        ValueError: The poles do not come in conjugate pairs (band too wide or too narrow?).
    """
    k = np.arange(1, order + 1)
    p = np.exp(1j * np.pi * (2 * k + order - 1) / (2 * order))  # analog low-pass prototype poles
    w1, w2 = (2 * fs * np.tan(np.pi * f / fs) for f in (lo, hi))  # pre-warped band edges (rad/s)
    bw, w0 = w2 - w1, math.sqrt(w1 * w2)
    pb = p * bw / 2
    sq = np.sqrt(pb**2 - w0**2 + 0j)
    pa = np.concatenate([pb + sq, pb - sq])  # 2*order analog band-pass poles
    pz = (2 * fs + pa) / (2 * fs - pa)  # bilinear transform
    up = pz[pz.imag > 0]
    if len(up) != order:
        raise ValueError("band-pass poles are not in conjugate pairs (band too wide or too narrow?)")
    sos = np.array([[1.0, 0.0, -1.0, 1.0, -2 * q.real, abs(q) ** 2] for q in up])  # zeros at z = +1 and -1
    zc = np.exp(1j * 2 * math.atan(w0 / (2 * fs)))  # centre frequency on the unit circle
    h = np.prod([(s[0] + s[1] / zc + s[2] / zc**2) / (1 + s[4] / zc + s[5] / zc**2) for s in sos])
    sos[0, :3] /= abs(h)
    return sos


def _sosfilt(sos, x, x0):
    """Filter x (n, ch) along axis 0 with second-order sections, transposed direct form II.

    Each channel c starts in the steady state of a constant input x0[c] (as scipy's sosfilt_zi * x[0]). Plain
    floats per channel: fast enough for 12 s at 200 Hz.
    """
    x = np.asarray(x, dtype=float)
    out = np.empty_like(x)
    for c in range(x.shape[1]):
        y = x[:, c].tolist()
        g = float(x0[c])
        for b0, b1, b2, _, a1, a2 in sos.tolist():
            G = g * (b0 + b1 + b2) / (1 + a1 + a2)  # steady-state output of this section
            z2 = g * b2 - a2 * G
            z1 = g * b1 - a1 * G + z2
            for i, xi in enumerate(y):
                yi = b0 * xi + z1
                z1 = b1 * xi - a1 * yi + z2
                z2 = b2 * xi - a2 * yi
                y[i] = yi
            g = G
        out[:, c] = y
    return out


def sosfiltfilt(sos, x, pad):
    """Zero-phase forward-backward filter along axis 0 with odd extension of `pad` samples at both ends.

    scipy.signal.sosfiltfilt's method, with a longer pad for the short live window.

    Args:
        sos: Second-order sections from butter_bandpass_sos.
        x: Signal, shape (n, ch).
        pad: Extension length in samples (limited to n - 1).

    Returns:
        The filtered signal, same shape as x.
    """
    x = np.asarray(x, dtype=float)
    pad = min(pad, len(x) - 1)
    ext = np.concatenate([2 * x[0] - x[pad:0:-1], x, 2 * x[-1] - x[-2 : -pad - 2 : -1]])
    y = _sosfilt(sos, ext, ext[0])
    y = _sosfilt(sos, y[::-1], y[-1])[::-1]
    return y[pad : pad + len(x)]


# ----------------------------------------------------------------------------------------------- quality and advice

HR_RANGE = (45.0, 180.0)  # bpm searched by beat_regularity
REG_MIN = 0.5  # beat regularity a clean pulse window reaches (set from the H10 check, see docs)
HALF_HR_TOL = 6.0  # bpm: the two halves of a clean window agree on the heart rate within this
JUMP_X = 3.0  # a 1-s piece swinging (peak to peak) over 3x the median piece = movement in the window


def beat_regularity(y, fs, hr_range=HR_RANGE):
    """Periodicity of one pulse waveform (the basic pipeline's band-passed phase).

    The normalised (unbiased) autocorrelation peak over the beat periods of hr_range. A pulse repeats every beat
    (r near 1); movement and noise do not (r low). When half the lag gives a nearly as high peak (at least 0.8 of
    it), that one is the beat (the longer lag is 2 beats).

    Returns:
        (r, hr_bpm): the peak value and the heart rate from its lag (parabolic interpolation); (0.0, None) if
        the waveform is too short, all zero, or has no peak in the range.
    """
    y = np.asarray(y, float) - np.mean(y)
    n = len(y)
    lo, hi = int(fs * 60.0 / hr_range[1]), min(n - 2, int(math.ceil(fs * 60.0 / hr_range[0])))
    if n < 4 or hi <= lo + 2 or not np.any(y):
        return 0.0, None
    nfft = 1 << (2 * n - 1).bit_length()
    ac = np.fft.irfft(np.abs(np.fft.rfft(y, nfft)) ** 2, nfft)[:n]
    ac = ac / ac[0] * n / (n - np.arange(n))  # unbiased, 1 at lag 0
    seg = ac[lo : hi + 1]
    pk = [i for i in range(1, len(seg) - 1) if seg[i] >= seg[i - 1] and seg[i] > seg[i + 1]]
    if not pk:
        return 0.0, None
    k = max(pk, key=lambda i: seg[i])
    for j in pk:  # sub-harmonic guard
        if abs(2 * (j + lo) - (k + lo)) <= 2 and seg[j] >= 0.8 * seg[k]:
            k = j
            break
    a, b, c = seg[k - 1], seg[k], seg[k + 1]
    d = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0  # parabolic peak interpolation
    return float(b), 60.0 * fs / (k + lo + d)


def pulse_quality(y, fs):
    """Quality of one RX's band-passed phase over the window.

    Checks the regularity and HR of the whole window and of each half, and looks for movement (a 1-s piece
    swinging over JUMP_X times the median piece).

    Returns:
        dict with reg and hr_bpm (whole window), reg_halves, hr_halves, jump_x, clean (bool) and why (the reasons
        when not clean, else "").
    """
    n = len(y)
    r, hr = beat_regularity(y, fs)
    (r1, h1), (r2, h2) = beat_regularity(y[: n // 2], fs), beat_regularity(y[n // 2 :], fs)
    m = int(fs)
    pp = np.array([np.ptp(y[i : i + m]) for i in range(0, n - m + 1, m)]) if n >= 2 * m else np.array([1.0])
    jump = float(pp.max() / np.median(pp)) if np.median(pp) > 0 else float("inf")
    why = []
    if jump > JUMP_X:
        why.append(f"movement (a 1-s swing {jump:.1f}x the median)")
    if min(r, r1, r2) < REG_MIN:
        why.append(f"irregular (regularity {min(r, r1, r2):.2f} < {REG_MIN:g})")
    if h1 is None or h2 is None or abs(h1 - h2) > HALF_HR_TOL:
        why.append("heart rate not steady across the window")
    return {
        "reg": r,
        "hr_bpm": hr,
        "reg_halves": [r1, r2],
        "hr_halves": [h1, h2],
        "jump_x": jump,
        "clean": not why,
        "why": "; ".join(why),
    }


def rank_best(marks):
    """Best saved position: the most regular beat (team's phase pipeline) among clean readings; when none is clean,
    none is best (the beam score alone picked movement, 2026-12-13)."""
    clean = [m for m in marks if m.get("q_clean") and m.get("q_reg") is not None]
    return max(clean, key=lambda m: m["q_reg"], default=None)


ANG_MIN_DB = 6.0  # the pulse angle means little under this beam score (table: about 0-3 dB)
ANG_MIN_COH = 0.5  # ... or under this coherence (same gates as the page's direction chart)
REG_SAME = 0.05  # beat regularity within this of another position counts as about the same
STEP = "2–3 mm"  # one placement step


def move_advice(s, have_s, win_s, marks, t_reset):
    """What to do next at the wrist, in plain words, from the current reading `s` (a result summary, or None
    while collecting) and the saved positions.

    Positions are compared (better / worse than the best so far), not steered by the sign of the angle: on the
    wrist that sign is not verified (real-valued IF mirror at bin 1, near field at ~3 mm, chip orientation in
    the strap unknown). The angle hint uses only "closer to 0° or not", which holds whatever the sign, because
    a pulse centred between two antennas gives them the same phase. Positions saved after the last Restart
    window (R) count as this position.

    Args:
        s: Current reading summary, or None while collecting.
        have_s: Seconds of data in the window.
        win_s: Window length, s.
        marks: Saved positions (reading summaries with n and label).
        t_reset: Time of the last Restart window, s since start.

    Returns:
        dict with state (wait, search, same, good, saved, save, better or worse), head (headline), lines (text)
        and, while waiting, progress (0..1).
    """
    if s is None or have_s < win_s - 0.25:
        left = max(0.0, win_s - have_s)
        return {
            "state": "wait",
            "head": "Hold still",
            "progress": min(1.0, have_s / win_s) if win_s else 1.0,
            "lines": [
                f"{left:.0f} s until a full {win_s:.0f}-s reading at this position.",
                "Moved since the last reading? Press R (Restart window) so the old position's data is dropped.",
            ],
        }
    here = [m for m in marks if m.get("t", -1) > t_reset]
    before = [m for m in marks if m.get("t", -1) <= t_reset]
    best_else = rank_best(before)
    here_best = rank_best(here)
    calibrated = bool(s.get("calibrated"))

    def usable(m, k):
        """True if reading m has a calibrated pair-k angle that passes the beam-score and coherence gates."""
        return (
            calibrated
            and m.get("calibrated")
            and m.get(f"pulse_{k}_deg") is not None
            and (m.get("beam_cv_db") or -1e9) >= ANG_MIN_DB
            and (m.get(f"coh_{k}") or 0) >= ANG_MIN_COH
        )

    ang = []
    off = []
    if not calibrated:
        ang.append("Angle hint off: no reflector calibration for this radar.")
    elif (s.get("beam_cv_db") or -1e9) < ANG_MIN_DB:
        ang.append(f"Angle hint off: pulse score under {ANG_MIN_DB:g} dB.")
    else:
        prev = before[-1] if before else None
        for k in ("A", "B"):
            if not usable(s, k):
                ang.append(f"Pair {k}: coherence {s.get(f'coh_{k}', 0):.2f} is under {ANG_MIN_COH:g}, no angle hint.")
                continue
            a = s[f"pulse_{k}_deg"]
            if abs(a) > bt.ANGLE_OK_DEG:
                off.append(k)
            t = f"Pair {k}: {a:+.0f}°" + (" (centred)" if abs(a) <= bt.ANGLE_OK_DEG else " (off centre)")
            if prev is not None and usable(prev, k):
                pa = prev[f"pulse_{k}_deg"]
                if abs(abs(a) - abs(pa)) >= 3.0:
                    t += f"; {abs(pa):.0f}° → {abs(a):.0f}° since {prev['label']}: " + (
                        "the last move centred it" if abs(a) < abs(pa) else "the last move took it off centre"
                    )
            ang.append(t + ".")
    ang_ok = calibrated and not off

    if not s.get("q_clean"):
        lines = [
            f"Why: {s.get('q_why') or 'no regular beat'}.",
            f"Slide {STEP} along the strap (across the artery), press R, and hold still.",
        ]
        ref = here_best or best_else
        if ref:
            lines.append(
                f"Best so far: ★ {ref['label']} (beat regularity {ref['q_reg']:.2f}). If a few steps each way "
                "find nothing better, go back there."
            )
        return {"state": "search", "head": "No clean pulse here: move", "lines": lines + ang}

    reg = s["q_reg"]
    if here_best is not None and (best_else is None or here_best["q_reg"] >= best_else["q_reg"] - REG_SAME):
        if best_else is not None and here_best["q_reg"] < best_else["q_reg"]:
            return {
                "state": "same",
                "head": f"{here_best['label']} is about as good as ★ {best_else['label']}",
                "lines": [
                    f"Beat regularity {here_best['q_reg']:.2f} vs {best_else['q_reg']:.2f}. Try one more "
                    f"{STEP} step; if that is worse, record at either."
                ]
                + ang,
            }
        if ang_ok:
            return {
                "state": "good",
                "head": f"Good spot: ★ {here_best['label']}. Record here",
                "lines": [
                    "Clean beat, the best so far"
                    + (", and the pulse angle within ±%g° on both pairs." % bt.ANGLE_OK_DEG if calibrated else "."),
                    f"To be sure, try one {STEP} step each way; come back here if both are worse.",
                ]
                + ang,
            }
        return {
            "state": "saved",
            "head": f"★ {here_best['label']} is the best so far",
            "lines": [
                f"Slide {STEP} further, press R, and compare. If the next position is worse, come back here "
                "and Record."
            ]
            + ang,
        }
    if best_else is None:
        return {
            "state": "save",
            "head": "Clean pulse: save this position (M)",
            "lines": [f"Then slide {STEP} along the strap, press R, and compare."] + ang,
        }
    d = reg - best_else["q_reg"]
    vs = f"beat regularity {reg:.2f} vs {best_else['q_reg']:.2f} at ★ {best_else['label']}"
    if d > REG_SAME:
        return {
            "state": "better",
            "head": f"Better than ★ {best_else['label']}: save it (M)",
            "lines": [vs + ".", f"Keep going the same way, {STEP} at a time, while it keeps improving."] + ang,
        }
    if d >= -REG_SAME:
        return {
            "state": "same",
            "head": f"About the same as ★ {best_else['label']}",
            "lines": [
                vs + ".",
                f"Save it (M) and try one more {STEP} step. If that is worse, ★ " f"{best_else['label']} is the spot.",
            ]
            + ang,
        }
    return {
        "state": "worse",
        "head": f"Worse than ★ {best_else['label']}: go back",
        "lines": [vs + ".", f"Return to ★ {best_else['label']}, then try {STEP} the other way."] + ang,
    }


# ----------------------------------------------------------------------------------------------- live engine


def hr_subharmonic(f, p, hr):
    """Correct a heart rate that locked onto the pulse's 2nd harmonic.

    Over 12 s the pulse's 2nd harmonic can beat the fundamental. If half the rate is still in the band and its
    peak (within 6 bpm of it) holds at least 40 % of the power at the original rate, take the half (refined with
    bt.hr_from_psd in that +-6 bpm band). Checked on 12-s windows of five
    recordings (2026-12-12). Of the 64 windows more than 15 % off the whole-recording rate, it fixed 5 and made
    none worse; the rest are noise, not harmonics.

    Args:
        f: PSD frequencies, Hz.
        p: PSD values.
        hr: Heart rate to check, bpm.

    Returns:
        (bpm, the PSD at that rate over the HR-band median, dB).
    """
    half = hr / 2.0
    band = (f >= bt.HR_BAND[0]) & (f <= bt.HR_BAND[1])
    med = float(np.median(p[band]))
    if half >= 60.0 * bt.HR_BAND[0]:
        pk = p[int(np.argmin(np.abs(60.0 * f - hr)))]
        sel = np.abs(60.0 * f - half) <= 6.0
        if sel.any() and p[sel].max() >= 0.4 * pk:
            hr = bt.hr_from_psd(f, p, band=((half - 6.0) / 60.0, (half + 6.0) / 60.0))[0]
    return hr, float(bt.db(p[int(np.argmin(np.abs(60.0 * f - hr)))] / med))


class Engine:
    """The live analysis: frames in (push, from the source thread), analysis out (state, for the page).

    push() keeps the range-bin spectra of the last window in ring buffers; loop() runs analyse_wrist or
    analyse_reflector in its own thread; the page's commands (marks, recordings, mode, calibration) are methods
    returning (ok, message). Shared state is guarded by self.lock.

    Args:
        info: Source info dict from the source's open().
        opt: Parsed command-line options (build_parser).
        cal_path: RX calibration file to load and to save to.
        out_dir: Folder for recordings.
        marks_dir: Folder for the marks files (and the H10 logs).
    """

    def __init__(self, info, opt, cal_path, out_dir=CAPTURES, marks_dir=LIVE_OUT):
        self.info, self.opt = info, opt
        self.fs = float(info["fs"])
        self.chirps, self.samples = int(info["chirps"]), int(info["samples"])
        self.lam = bt.C0 / (0.5 * (info["f0"] + info["f1"]))
        self.bin_m = bt.C0 / (2 * (info["f1"] - info["f0"]))
        half = self.samples // 2
        self.an_bins = [b for b in opt.bins if 0 < b < half]
        if not self.an_bins:
            raise SystemExit("no usable range bins (bin 0 has no phase)")
        self.prof_bins = list(range(min(16, half)))
        self.far = [bt.FAR_BIN] if self.chirps > 1 and bt.FAR_BIN < half else []
        self.basic_bin = opt.basic_bin if opt.basic_bin is not None and 0 < opt.basic_bin < half else None
        self.bins = sorted(
            set(self.prof_bins) | set(self.an_bins) | set(self.far) | ({self.basic_bin} if self.basic_bin else set())
        )
        self.col = {b: k for k, b in enumerate(self.bins)}
        self.E = bt.dft_matrix(self.samples, self.bins)
        # "basic processing" (the team's offline pipeline): np.hanning window + FFT, chirps averaged, phase of one
        # bin per RX, unwrapped, Butterworth band-pass. Same bins, its own (symmetric) window.
        self.Eh = (
            np.exp(-2j * np.pi * np.outer(np.arange(self.samples), self.bins) / self.samples)
            * np.hanning(self.samples)[:, None]
        ).astype(np.complex64)
        self.basic_rx = [r for r in opt.basic_rx if r in (1, 2, 3)] or [1, 2, 3]
        self.basic_sos = butter_bandpass_sos(opt.basic_order, opt.basic_band[0], opt.basic_band[1], float(info["fs"]))
        self.win_n = max(2, int(round(opt.win * self.fs)))
        self.ring = np.zeros((self.win_n + int(round(2 * self.fs)), 3, self.chirps, len(self.bins)), np.complex64)
        self.ringh = np.zeros_like(self.ring)
        self.raw = np.zeros((max(2, int(round(4.0 * self.fs))), 3, self.samples), np.float32)  # chirp-averaged
        self.noise = bt.noise_band(self.fs, opt.noise_band)
        self.lock = threading.Lock()
        self.n_total = self.n_valid = 0
        self.t_next_us = 1_000_000.0
        self.last_push = None
        self.push_times = collections.deque(maxlen=4000)
        self.gaps, self.gap_msgs = 0, collections.deque(maxlen=5)
        self.mode = "wrist"
        self.cal_path = cal_path
        self.cal = None if opt.no_cal else bt.load_cal(cal_path)
        self.out_dir, self.marks_dir = out_dir, marks_dir
        self.session = stamp()
        self.rec, self.saved, self.messages = None, [], collections.deque(maxlen=6)
        self.history = collections.deque(maxlen=HISTORY)
        self.marks = []
        self.t_reset = -1.0  # last Restart window (s since start): marks after it = the current position
        self.result = self.refl = None
        self.error = self.error_an = None
        self.t_start = time.time()
        self.seen = -1
        self.prev_axis = None
        self.h10 = None  # H10Live when --h10

    # -- input
    def push(self, frames):
        """Add frames to the analysis ring buffers and to the running recording, if any.

        A recording that is complete is written to disk in a background thread.

        Args:
            frames: (k, 3, chirps, samples) 12-bit ADC codes.
        """
        frames = np.asarray(frames)
        k = len(frames)
        if not k:
            return
        x = frames.astype(np.float32)
        x -= x.mean(axis=-1, keepdims=True)
        X = x @ self.E  # (k, 3, chirps, bins)
        Xh = x @ self.Eh
        rawm = frames.mean(axis=2, dtype=np.float32)  # (k, 3, samples)
        step = 1e6 / self.fs
        with self.lock:
            t_us = self.t_next_us + step * np.arange(k)
            ring_put(self.ring, self.n_total, X)
            ring_put(self.ringh, self.n_total, Xh)
            ring_put(self.raw, self.n_total, rawm)
            self.n_total += k
            self.n_valid += k
            self.t_next_us = float(t_us[-1]) + step
            self.last_push = time.time()
            self.push_times.append((self.last_push, k))
            rec = self.rec
            if rec is not None:
                take = min(rec["n"] - rec["got"], k)
                rec["frames"].append(np.array(frames[:take], dtype=np.uint16))
                rec["t_us"].append(np.rint(t_us[:take]).astype(np.int64))
                rec["got"] += take
                if rec["got"] >= rec["n"]:
                    self.rec = None
                    threading.Thread(target=self._write_rec, args=(rec,), daemon=True).start()

    def gap(self, msg):
        """Frames were lost (or a replay jumped): restart the analysis window; recordings get a time jump.

        The jump is the time since the last push, at least 2 frame periods; msg is kept for the page.
        """
        with self.lock:
            self.gaps += 1
            self.n_valid = 0
            lost_s = time.time() - self.last_push if self.last_push else 0.0
            self.t_next_us += 1e6 * max(2.0 / self.fs, lost_s)
            if self.rec is not None:
                self.rec["gaps"] += 1
            self.gap_msgs.append(f"{datetime.datetime.now():%H:%M:%S} {msg}")

    def reset(self):
        """Restart the analysis window (page: R); marks saved after this count as the current position."""
        with self.lock:
            self.n_valid = 0
            self.result = None
            self.t_reset = time.time() - self.t_start
        return True, "window restarted: hold still"

    # -- analysis
    def loop(self, stop):
        """Analyse the current mode every --update seconds until stop is set; errors go to error_an."""
        while not stop.is_set():
            t0 = time.perf_counter()
            try:
                if self.mode == "reflector":
                    self.analyse_reflector()
                else:
                    self.analyse_wrist()
                self.error_an = None
            except (Exception, SystemExit) as e:  # bt raises SystemExit for data it cannot use
                self.error_an = f"{type(e).__name__}: {e}"
            stop.wait(max(0.05, self.opt.update - (time.perf_counter() - t0)))

    def analyse_wrist(self):
        """Score the last --win seconds at the wrist, as beamform_test.py does, plus the basic processing.

        Until MIN_S seconds (or the whole window, if shorter) are in, the result only says how much has been
        collected. Nothing is done if no frames arrived since the last analysis. The result goes to self.result
        and its summary to self.history.
        """
        with self.lock:
            n = min(self.n_valid, self.win_n)
            X = ring_last(self.ring, self.n_total, n) if n else None
            Xh = ring_last(self.ringh, self.n_total, n) if n else None
            cal, seq = self.cal, self.n_total
        fs = self.fs
        need = int(round(min(MIN_S, self.opt.win) * fs))
        if n < need:
            with self.lock:
                self.result = {"collecting": True, "have_s": n / fs, "need_s": need / fs}
            return
        if seq == self.seen:
            return
        if cal:
            X[:, 0] *= np.complex64(np.exp(-1j * cal["phase_A_rad"]))
            X[:, 1] *= np.complex64(np.exp(-1j * cal["phase_B_rad"]))
        S = np.ascontiguousarray(X.mean(axis=2).transpose(1, 2, 0))  # (rx, bins, n), chirps averaged
        bands = (bt.PULSE_BAND, self.noise)
        dur = n / fs
        seg_s = min(4.0, max(2.0, dur / 4.0))
        nseg = min(n, int(round(seg_s * fs)))
        starts = bt.seg_starts(n, nseg)
        n_all = len(starts)
        col, an = self.col, self.an_bins
        # beamform_test's artifact rule: leave out segments with pulse-band power over ARTIFACT_X x the median
        # (only if the remaining segments are still usable)
        xa = S[:, [col[b] for b in an]].reshape(3 * len(an), n)
        fseg = np.abs(np.fft.fftfreq(nseg, 1.0 / fs))
        pband = (fseg >= bt.PULSE_BAND[0]) & (fseg <= bt.PULSE_BAND[1])
        hw = bt.hann(nseg)
        pw = np.array(
            [np.sum(np.abs(np.fft.fft(bt.detrend(xa[:, s : s + nseg]) * hw, axis=1)[:, pband]) ** 2) for s in starts]
        )
        good = [s for s, p in zip(starts, pw) if p <= bt.ARTIFACT_X * np.median(pw)]
        if len(good) < n_all and bt.starts_usable(good, n, nseg):
            starts = good
        scan = []
        for b in an:
            d = bt.bin_scores(S[:, col[b]], fs, bands, seg_s, starts)
            d.update(bin=b, range_cm=100.0 * b * self.bin_m)
            scan.append(d)
        best = max(scan, key=lambda d: d["beam_cv_db"])
        b = best["bin"]
        xb = S[:, col[b]]
        best_rx = int(np.argmax(best["snr_rx_db"]))
        # pulse waveform without a circle fit: on the eval-kit recording of 2026-12-12 the paper's circle fit
        # gave 90-3300 um p2p over 12-s windows (the 1-s fits cannot place the centre at the wrist)
        wave = bt.pulse_axis(np.conj(best["_w"]) @ xb, fs, prev=self.prev_axis)
        self.prev_axis = wave["axis"]
        wave["hr_bpm"], wave["hr_peak_db"] = hr_subharmonic(wave["f"], wave["psd"], wave["hr_bpm"])
        Sn = best["_Sn"]
        noise_coh = max(abs(Sn[i, j]) / math.sqrt(Sn[i, i].real * Sn[j, j].real) for i, j in ((0, 1), (0, 2), (1, 2)))

        chirps = None
        if self.chirps > 1:

            def level(x):  # mean PSD in the noise band, dB re 1 LSB^2/Hz
                return float(bt.db(bt.band_cov(x[None, :], fs, bands, seg_s, starts=starts)[1][0, 0].real))

            Spc, Snc = bt.band_cov(X[:, :, 0, col[b]].T, fs, bands, seg_s, starts=starts)
            one_snr = bt.db(np.diag(Spc).real / np.diag(Snc).real)
            rxn = [level((X[:, r, 0, col[b]] - X[:, r, 1, col[b]]) / np.sqrt(2)) for r in range(3)]
            one = [level(X[:, r, 0, col[b]]) for r in range(3)]
            chirps = {
                "bin": b,
                "rx": bt.RX_NAMES[best_rx],
                "n": self.chirps,
                "gain_db": float(best["snr_rx_db"][best_rx] - one_snr[best_rx]),
                "expected_db": float(bt.db(self.chirps)),
                "frame_noise_excess_db": float(np.mean([o - r for o, r in zip(one, rxn)])),
                "receiver_noise_db": rxn,
                "noise_avg_db": [level(S[r, col[b]]) for r in range(3)],
            }
            if self.far:
                F = col[self.far[0]]
                chirps.update(
                    far_bin=self.far[0],
                    far_avg_gain_db=float(np.mean([level(X[:, r, 0, F]) - level(S[r, F]) for r in range(3)])),
                )

        paper = next((d for d in scan if d["bin"] == 1), None)
        uA, uB = bt.pair_u(best["_Sp"], 0, 2), bt.pair_u(best["_Sp"], 1, 2)
        prof = bt.db(np.abs(S[:, [col[k] for k in self.prof_bins]].mean(axis=2)) ** 2)
        wv = wave["wave"]
        L = min(len(wv), int(round(8 * fs)))
        dec = max(1, int(round(fs / 50.0)))
        h10_hr = self.h10.window_hr(dur) if self.h10 else None
        ecg = self.h10.ecg_segment(time.time(), 8.0) if self.h10 else None
        basic = self.basic(Xh, b, L, dec, h10_hr)
        bq = basic["quality"][basic["best"]]
        summ = {
            "t": round(time.time() - self.t_start, 2),
            "clock": datetime.datetime.now().strftime("%H:%M:%S"),
            "q_reg": bq["reg"],
            "q_hr_bpm": bq["hr_bpm"],
            "q_rx": basic["rx"][basic["best"]],
            "q_clean": bq["clean"],
            "q_why": bq["why"],
            "q_bin": basic["bin"],
            "q_p2p_rad": basic["p2p_rad"][basic["best"]],
            "h10_hr_bpm": h10_hr,
            "h10_diff_bpm": bq.get("h10_diff"),
            "beam_cv_db": best["beam_cv_db"],
            "best_bin": b,
            "best_range_cm": best["range_cm"],
            "best_rx": bt.RX_NAMES[best_rx],
            "best_rx_db": best["snr_rx_db"][best_rx],
            "snr_rx_db": best["snr_rx_db"],
            "pulse_A_deg": best["pulse_A"],
            "pulse_B_deg": best["pulse_B"],
            "uA": uA,
            "uB": uB,
            "coh_A": best["coh_A"],
            "coh_B": best["coh_B"],
            "raw_A_deg": paper["static_A"] if paper else None,
            "raw_B_deg": paper["static_B"] if paper else None,
            "hr_bpm": wave["hr_bpm"],
            "hr_peak_db": wave["hr_peak_db"],
            "p2p_lsb": wave["p2p_lsb"],
            "axis_frac": wave["axis_frac"],
            "window_s": dur,
            "calibrated": bool(cal),
        }
        res = {
            "collecting": False,
            "summary": summ,
            "seconds": dur,
            "seg_s": seg_s,
            "segments": f"{len(starts)} of {n_all}",
            "scan": [{k: v for k, v in d.items() if not k.startswith("_")} for d in scan],
            "steered_u": best["steered_u"],
            "steered_db": best["steered_db"],
            "beam_weights": best["beam_weights"],
            "noise_coherence_max": noise_coh,
            "chirps": chirps,
            "profile": {
                "bins": self.prof_bins,
                "range_cm": [100.0 * k * self.bin_m for k in self.prof_bins],
                "rx_db": prof,
            },
            "wave": {"t": (np.arange(len(wv) - L, len(wv))[::dec] - len(wv)) / fs, "lsb": wv[-L:][::dec]},
            "basic": basic,
            "ecg": ecg,
        }
        with self.lock:
            self.result = bt.jsonable(res)
            self.history.append(bt.jsonable(summ))
            self.seen = seq

    def basic(self, Xh, best_bin, L, dec, h10_hr=None):
        """The team's basic processing on the live window: chirps averaged, phase of one bin per RX, unwrapped,
        zero-phase Butterworth band-pass (radians). Bin: --basic-bin, else the page's best bin.

        Args:
            Xh: Hann-windowed spectra of the window, (n, 3, chirps, bins).
            best_bin: The page's best bin (used without --basic-bin).
            L: Number of most recent samples to return as waveforms.
            dec: Decimation factor of the returned waveforms.
            h10_hr: H10 heart rate over the window; when given, an RX is clean only if its HR agrees within
                H10_TOL.

        Returns:
            dict for the page: bin, RX names, waveforms (t, rad), p2p_rad, quality per RX (pulse_quality), best (the
            most regular RX, among the H10-matched ones if any) and the filter description.
        """
        bb = self.basic_bin or best_bin
        R = Xh[:, :, :, self.col[bb]].mean(axis=2)  # (n, 3)
        ph = np.unwrap(np.angle(R[:, [r - 1 for r in self.basic_rx]]), axis=0)
        yw = sosfiltfilt(self.basic_sos, ph, int(round(3 * self.fs)))
        q = [pulse_quality(yw[:, i], self.fs) for i in range(yw.shape[1])]
        if h10_hr is not None:  # H10 reference: the HR must agree
            for x in q:
                x["h10_diff"] = (x["hr_bpm"] - h10_hr) if x["hr_bpm"] else None
                x["h10_match"] = x["h10_diff"] is not None and abs(x["h10_diff"]) <= H10_TOL
                if not x["h10_match"]:
                    x["clean"] = False
                    x["why"] = "; ".join(
                        filter(
                            None,
                            [
                                x["why"],
                                "radar HR "
                                + (f"{x['hr_bpm']:.0f}" if x["hr_bpm"] else "-")
                                + f" vs H10 {h10_hr:.0f} bpm",
                            ],
                        )
                    )
        match = [i for i, x in enumerate(q) if x.get("h10_match")]
        cand = match or range(len(q))
        k = max(cand, key=lambda i: q[i]["reg"])  # best RX = most regular beat (among the H10-matched, if any)
        y = yw[-L:]
        lo, hi = self.opt.basic_band
        return {
            "bin": int(bb),
            "fixed": self.basic_bin is not None,
            "rx": [f"RX{r}" for r in self.basic_rx],
            "t": (np.arange(-L, 0)[::dec]) / self.fs,
            "rad": [y[::dec, i] for i in range(y.shape[1])],
            "p2p_rad": [float(np.ptp(y[:, i])) for i in range(y.shape[1])],
            "quality": q,
            "best": k,
            "reg_min": REG_MIN,
            "h10_hr": h10_hr,
            "h10_tol": H10_TOL,
            "filter": f"Butterworth order {self.opt.basic_order}, {lo:g}-{hi:g} Hz, zero-phase",
        }

    def analyse_reflector(self):
        """Reflector mode: measure the RX phase offsets on a still reflector, for the calibration.

        Uses the chirp-averaged raw frames of up to the last 4 s (at least 1 s), finds the strongest bin within
        --refl-bins and measures the pair A and B phases there, their spread over 0.5-s blocks, the gains and the
        static fraction, with warnings in notes. With a calibration loaded, it also gives the angle after it.
        The result goes to self.refl.
        """
        with self.lock:
            m = min(self.n_valid, len(self.raw))
            raw = ring_last(self.raw, self.n_total, m) if m else None
            cal = self.cal
        fs = self.fs
        if m < int(round(1.0 * fs)):
            with self.lock:
                self.refl = {"collecting": True, "have_s": m / fs, "need_s": 1.0}
            return
        lo, hi = int(self.opt.refl_bins[0]), min(int(self.opt.refl_bins[1]), self.samples // 2 - 2)
        Xr = bt.range_bins(raw[:, :, None, :], 0, m, np.arange(0, hi + 2))[:, :, 0, :]  # (m, rx, bins)
        coh = np.abs(Xr.mean(axis=0))
        prof = bt.db(np.mean(coh**2, axis=0))
        k = lo + int(np.argmax(prof[lo : hi + 1]))
        xk = Xr[:, :, k]
        c = xk.mean(axis=0)
        ph = {"A": float(np.angle(c[0] * np.conj(c[2]))), "B": float(np.angle(c[1] * np.conj(c[2])))}
        L = max(1, int(round(0.5 * fs)))
        blk = xk[: (m // L) * L].reshape(m // L, L, 3).mean(axis=1)
        sd = {
            nm: float(np.degrees(np.std(bt.wrap(np.angle(blk[:, o] * np.conj(blk[:, r])) - ph[nm]))))
            for nm, o, r in bt.PAIRS
        }
        res = {
            "collecting": False,
            "capture": "live: " + self.info["desc"],
            "made": now_iso(),
            "seconds": m / fs,
            "bin": k,
            "range_m": k * self.bin_m,
            "peak_over_median_db": float(prof[k] - np.median(prof[lo : hi + 1])),
            "phase_A_rad": ph["A"],
            "phase_B_rad": ph["B"],
            "phase_A_deg": math.degrees(ph["A"]),
            "phase_B_deg": math.degrees(ph["B"]),
            "phase_spread_deg": sd,
            "gain_vs_rx3": [float(abs(v) / abs(c[2])) for v in c],
            "static_fraction": [float(abs(c[r]) ** 2 / np.mean(np.abs(xk[:, r]) ** 2)) for r in range(3)],
            "search_bins": [lo, hi],
            "notes": [],
            "profile": {"bins": list(range(hi + 1)), "db": prof[: hi + 1] - prof[lo : hi + 1].max()},
        }
        if k in (lo, hi):
            res["notes"].append("the strongest return is at the edge of the search range")
        if res["peak_over_median_db"] < 15:
            res["notes"].append("the reflector is less than 15 dB over the other bins: bigger plate or less clutter")
        if min(res["static_fraction"]) < 0.9:
            res["notes"].append("the return is not steady (static fraction < 0.9): keep the kit and the plate still")
        if cal:
            res["angle_after_cal_deg"] = {
                nm: bt.u_to_deg(bt.wrap(ph[nm] - cal[f"phase_{nm}_rad"]) / (2 * np.pi * bt.D_LAMBDA))
                for nm in ("A", "B")
            }
        with self.lock:
            self.refl = bt.jsonable(res)

    # -- commands from the page (each returns (ok, message))
    def set_mode(self, mode):
        """Switch between "wrist" and "reflector" mode; the current result is dropped."""
        if mode not in ("wrist", "reflector"):
            return False, "unknown mode"
        with self.lock:
            self.mode = mode
            self.result = self.refl = None
            self.seen = -1
        return True, f"{mode} mode"

    def save_calibration(self):
        """Save the current reflector reading as the calibration file and load it (reflector mode only)."""
        with self.lock:
            r = self.refl
        if self.mode != "reflector" or not r or r.get("collecting"):
            return False, "switch to the reflector mode and wait for a reading first"
        bt.save_cal(r, self.cal_path)
        with self.lock:
            self.cal = bt.load_cal(self.cal_path)
            self.seen = -1
        return True, (
            f"saved {os.path.basename(self.cal_path)}: A {r['phase_A_deg']:+.1f}°, B {r['phase_B_deg']:+.1f}°"
            + (" (warnings: " + "; ".join(r["notes"]) + ")" if r["notes"] else "")
        )

    def add_mark(self, label):
        """Save the current wrist reading as a position mark and write the marks files.

        Args:
            label: Name for the position (control characters removed, at most 40 characters); default P<n>.
        """
        label = re.sub(r"[\x00-\x1f]", "", str(label or "")).strip()[:40]
        with self.lock:
            r = self.result
            if self.mode != "wrist" or not r or r.get("collecting"):
                return False, "no score yet: wait for the first reading"
            n = len(self.marks) + 1
            m = dict(r["summary"], n=n, label=label or f"P{n}")
            self.marks.append(m)
        self.save_marks()
        hr = f", HR {m['q_hr_bpm']:.0f}" if m.get("q_hr_bpm") else ""
        if m.get("h10_hr_bpm"):
            hr += f" (H10 {m['h10_hr_bpm']:.0f})"
        state = "clean" if m.get("q_clean") else f"NOT clean ({m.get('q_why')}): not ranked"
        return True, f"saved {m['label']}: beat regularity {m['q_reg']:.2f}{hr} ({m['q_rx']}), {state}"

    def clear_marks(self):
        """Forget the marks and start a new session name; files already written stay."""
        with self.lock:
            self.marks = []
            self.session = stamp()
        return True, "marks cleared (the saved files stay)"

    def marks_csv(self):
        """Return the marks as CSV text with the MARK_FIELDS columns (floats to 2 decimals)."""
        out = io.StringIO()
        w = csv.writer(out, lineterminator="\n")
        w.writerow(MARK_FIELDS)
        with self.lock:
            rows = [dict(m) for m in self.marks]
        for m in rows:
            w.writerow(
                [
                    "" if m.get(f) is None else (f"{m[f]:.2f}" if isinstance(m.get(f), float) else m[f])
                    for f in MARK_FIELDS
                ]
            )
        return out.getvalue()

    def save_marks(self):
        """Write marks_<session>.json and .csv to marks_dir; a failure becomes a message on the page."""
        try:
            os.makedirs(self.marks_dir, exist_ok=True)
            base = os.path.join(self.marks_dir, f"marks_{self.session}")
            with self.lock:
                data = {
                    "source": self.info["desc"],
                    "settings": self.settings_text(),
                    "session": self.session,
                    "calibration": self.cal_text(),
                    "marks": list(self.marks),
                }
            bt.write_json(base + ".json", data)
            with open(base + ".csv", "w", newline="\n") as fh:
                fh.write(self.marks_csv())
        except OSError as e:
            self.messages.append(f"marks not saved: {e}")

    def start_record(self, seconds, name):
        """Start recording the next frames; push() collects them and the file is written when complete.

        Args:
            seconds: Length, 1-600 s.
            name: Name for the capture folder (cleaned by safe_name; default by source kind).
        """
        try:
            seconds = float(seconds)
        except (TypeError, ValueError):
            return False, "seconds?"
        if not 1.0 <= seconds <= 600.0:
            return False, "record 1-600 s"
        name = safe_name(name, {"evalkit": "evkit", "board-stream": "bflive"}.get(self.info["kind"], "replay"))
        with self.lock:
            if self.rec is not None:
                return False, "already recording"
            self.rec = {
                "name": name,
                "n": max(2, int(round(seconds * self.fs))),
                "got": 0,
                "frames": [],
                "t_us": [],
                "gaps": 0,
                "started": now_iso(),
            }
        return True, f"recording {seconds:g} s as {name}: hold still"

    def _write_rec(self, rec):
        """Write a finished recording as a capture folder <name>_<stamp> in out_dir (our capture format).

        The folder holds RadarIfxAvian_00/ (radar.npy, config.json, meta.json, format.version),
        radar_timestamps_us.npy and live_view.json (settings, calibration, last reading, marks). Errors become a
        message on the page.
        """
        try:
            folder = os.path.join(self.out_dir, f"{rec['name']}_{stamp()}")
            k = 2
            while os.path.exists(folder):
                folder = os.path.join(self.out_dir, f"{rec['name']}_{stamp()}_{k}")
                k += 1
            rd = os.path.join(folder, "RadarIfxAvian_00")
            os.makedirs(rd)
            radar = np.concatenate(rec["frames"])
            np.save(os.path.join(rd, "radar.npy"), radar)
            with open(os.path.join(rd, "config.json"), "w", newline="\n") as fh:
                json.dump({"device_config": {"fmcw_single_shape": self.info["shape"]}}, fh, indent=4)
            meta = {
                "adc_resolution": 12,
                "description": "BGT60TR13C FMCW Radar Sensor",
                "source": self.info["desc"],
                "recorded_by": "host/beamform_live.py",
                "date_captured": rec["started"],
                "frames": int(len(radar)),
                "gaps": rec["gaps"],
            }
            meta.update(self.info.get("meta", {}))
            bt.write_json(os.path.join(rd, "meta.json"), meta)
            with open(os.path.join(rd, "format.version"), "w", newline="\n") as fh:
                fh.write("1.0.0")
            np.save(os.path.join(folder, "radar_timestamps_us.npy"), np.concatenate(rec["t_us"]))
            with self.lock:
                last = self.result.get("summary") if self.result else None
                marks = list(self.marks)
            bt.write_json(
                os.path.join(folder, "live_view.json"),
                {
                    "settings": self.settings_text(),
                    "calibration": self.cal_text(),
                    "last_reading": last,
                    "marks": marks,
                    "note": "device check, not study data",
                },
            )
            rel = os.path.relpath(folder, bt.FW2)
            item = {
                "rel": rel,
                "path": folder,
                "seconds": len(radar) / self.fs,
                "gaps": rec["gaps"],
                "msg": f"saved {rel} ({len(radar) / self.fs:.1f} s"
                + (f", {rec['gaps']} gap(s)" if rec["gaps"] else "")
                + f") - offline: python host/beamform_test.py {rel}",
            }
            with self.lock:
                self.saved.append(item)
            print("   " + item["msg"])
        except Exception as e:  # noqa: BLE001 - shown on the page
            self.messages.append(f"recording not saved: {type(e).__name__}: {e}")

    # -- state for the page
    def settings_text(self):
        """One-line summary of the radar settings (a shorter one if the shape lacks keys)."""
        s = self.info["shape"]
        try:
            return (
                f"{int(s['num_chirps_per_frame'])} chirps × {int(s['num_samples_per_chirp'])} samples, "
                f"{self.fs:.0f} frames/s, chirp every {1e3 * float(s['chirp_repetition_time_s']):.3f} ms, "
                f"IF gain {s['if_gain_dB']} dB, high-pass {float(s['hp_cutoff_Hz']) / 1e3:g} kHz, "
                f"TX power {s['tx_power_level']}"
            )
        except (KeyError, TypeError, ValueError):
            return f"{self.chirps} chirps × {self.samples} samples, {self.fs:.0f} frames/s"

    def cal_text(self):
        """One-line summary of the loaded calibration (file, pair phases, date), or None without one."""
        c = self.cal
        if not c:
            return None
        return (
            f"{os.path.basename(self.cal_path)}: A {c['phase_A_deg']:+.1f}°, B {c['phase_B_deg']:+.1f}° "
            f"(made {str(c.get('made', '?'))[:16]})"
        )

    def state(self):
        """Everything the page shows, as JSON text (the /state answer).

        Includes the source and settings, measured frame rate (last 5 s), window fill, the current result or
        reflector reading, 2 min of history, marks and the best one, the next-move advice and the H10 state.
        """
        with self.lock:
            now = time.time()
            pts = [(t, k) for t, k in self.push_times if now - t <= 5.0]
            fps = (
                sum(k for _, k in pts[1:]) / (pts[-1][0] - pts[0][0])
                if len(pts) > 2 and pts[-1][0] - pts[0][0] > 0.5
                else None
            )
            t_now = now - self.t_start
            hist = [h for h in self.history if h["t"] >= t_now - 120.0]
            best = max(
                self.history, key=lambda h: h["beam_cv_db"] if h["beam_cv_db"] is not None else -1e9, default=None
            )
            best_mark = rank_best(self.marks)
            res = self.result
            advice = (
                move_advice(
                    res["summary"] if res and not res.get("collecting") else None,
                    min(self.n_valid, self.win_n) / self.fs,
                    self.opt.win,
                    self.marks,
                    self.t_reset,
                )
                if self.mode == "wrist"
                else None
            )
            rec = self.rec
            st = {
                "source": self.info["desc"],
                "kind": self.info["kind"],
                "mode": self.mode,
                "settings": self.settings_text(),
                "fs": self.fs,
                "fps_measured": fps,
                "frames": self.n_total,
                "gaps": self.gaps,
                "gap_msgs": list(self.gap_msgs),
                "window_s": self.opt.win,
                "have_s": min(self.n_valid, self.win_n) / self.fs,
                "t_now": t_now,
                "stale_s": (now - self.last_push) if self.last_push else None,
                "calibration": self.cal_text(),
                "recording": (
                    {"name": rec["name"], "got_s": rec["got"] / self.fs, "n_s": rec["n"] / self.fs} if rec else None
                ),
                "saved": self.saved[-3:],
                "messages": list(self.messages),
                "error": self.error,
                "error_an": self.error_an,
                "result": self.result if self.mode == "wrist" else None,
                "refl": self.refl if self.mode == "reflector" else None,
                "history": [
                    {
                        "t": h["t"] - t_now,
                        "beam": h["beam_cv_db"],
                        "rx": h["snr_rx_db"],
                        "clock": h["clock"],
                        "A": h.get("pulse_A_deg"),
                        "B": h.get("pulse_B_deg"),
                        "cohA": h.get("coh_A"),
                        "cohB": h.get("coh_B"),
                        "hr": h.get("q_hr_bpm"),
                        "h10": h.get("h10_hr_bpm"),
                        "clean": h.get("q_clean"),
                    }
                    for h in hist
                ],
                "trail": [[h["uA"], h["uB"]] for h in list(self.history)[-20:] if h["t"] >= t_now - 30.0],
                "marks": self.marks,
                "best": best,
                "best_mark": best_mark,
                "advice": advice,
                "angle_ok_deg": bt.ANGLE_OK_DEG,
                "pulse_band": bt.PULSE_BAND,
                "noise_band": self.noise,
                "bin_cm": 100.0 * self.bin_m,
                "chirps": self.chirps,
                "h10": self.h10.state() if self.h10 else None,
            }
            st = bt.jsonable(st)
        return json.dumps(st, allow_nan=False)


# ----------------------------------------------------------------------------------------------- web server


def make_handler(engine):
    """Return the HTTP request handler class bound to engine (the page, /state, /marks.csv and the POST commands)."""

    class Handler(BaseHTTPRequestHandler):
        """Serves the page and its JSON API to this computer only."""

        server_version = "beamform_live"

        def log_message(self, fmt, *args):
            """Do not log each request."""
            pass

        def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
            """Send a complete response (not cached) with optional extra headers."""
            data = body.encode("utf-8") if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def _local(self):
            """Only this computer's own pages: Host must be 127.0.0.1 or localhost (stops DNS-rebinding tricks)."""
            host = (self.headers.get("Host") or "").rsplit(":", 1)[0].strip("[]").lower()
            return host in ("127.0.0.1", "localhost")

        def do_GET(self):
            """Serve the page (/ or /index.html), the state JSON (/state) or the marks CSV (/marks.csv)."""
            if not self._local():
                return self._send(403, '{"ok": false, "msg": "forbidden"}')
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                try:
                    with open(PAGE_FILE, encoding="utf-8") as fh:
                        return self._send(200, fh.read(), "text/html; charset=utf-8")
                except OSError as e:
                    return self._send(500, f"page missing: {e}", "text/plain; charset=utf-8")
            if path == "/state":
                return self._send(200, engine.state())
            if path == "/marks.csv":
                return self._send(
                    200,
                    engine.marks_csv(),
                    "text/csv; charset=utf-8",
                    {"Content-Disposition": f'attachment; filename="marks_{engine.session}.csv"'},
                )
            self._send(404, '{"ok": false, "msg": "not found"}')

        def do_POST(self):
            """Run a page command (/mark, /reset, /record, /mode, /savecal, /clearmarks) with a JSON object body.

            Answers {"ok": ..., "msg": ...}; errors in the command are reported in it.
            """
            # The page sends X-Live: 1. Another site's page cannot add that header without a CORS
            # preflight, which this server never answers.
            if not self._local() or self.headers.get("X-Live") != "1":
                return self._send(403, '{"ok": false, "msg": "forbidden"}')
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n).decode("utf-8")) if n else {}
                if not isinstance(body, dict):
                    raise ValueError
            except ValueError:
                return self._send(400, '{"ok": false, "msg": "bad request"}')
            routes = {
                "/mark": lambda: engine.add_mark(body.get("label")),
                "/reset": engine.reset,
                "/record": lambda: engine.start_record(body.get("seconds"), body.get("name")),
                "/mode": lambda: engine.set_mode(body.get("mode")),
                "/savecal": engine.save_calibration,
                "/clearmarks": engine.clear_marks,
            }
            fn = routes.get(self.path.split("?", 1)[0])
            if fn is None:
                return self._send(404, '{"ok": false, "msg": "not found"}')
            try:
                ok, msg = fn()
            except (Exception, SystemExit) as e:  # noqa: BLE001 - reported to the page
                ok, msg = False, f"{type(e).__name__}: {e}"
            self._send(200, json.dumps({"ok": ok, "msg": msg}))

    return Handler


def start_server(engine, port):
    """Create the HTTP server on 127.0.0.1 at port, or the next free one of 10 (port 0: any free port).

    Returns:
        The ThreadingHTTPServer (not yet serving).

    Raises:
        SystemExit: No free port.
    """
    last = None
    for p in ([0] if port == 0 else range(port, port + 10)):
        try:
            srv = ThreadingHTTPServer(("127.0.0.1", p), make_handler(engine))
            srv.daemon_threads = True
            return srv
        except OSError as e:
            last = e
    raise SystemExit(f"no free port from {port} ({last})")


# ----------------------------------------------------------------------------------------------- main


def build_parser():
    """Return the command-line parser."""
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Procedure and how to read the results: docs/beamforming_test.md",
    )
    ap.add_argument("--replay", metavar="CAPTURE", help="replay a capture folder in real time instead of the eval kit")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed (default 1)")
    ap.add_argument(
        "--stream",
        action="store_true",
        help="our PCB (firmware_v2 2.3.0+) live over USB: radar frames straight to the PC, 1 chirp per "
        "frame, nothing written to the board's flash",
    )
    ap.add_argument(
        "--h10",
        nargs="?",
        const="Polar H10",
        metavar="NAME",
        help="Polar H10 heart rate as the reference (Bluetooth, standard HR service, no pairing): a "
        "position is clean only when the radar HR agrees within 5 bpm. NAME = part of the strap name "
        "(default 'Polar H10')",
    )
    ap.add_argument(
        "--h10-no-ecg",
        action="store_true",
        help="with --h10: heart rate only, no ECG plot (no Bluetooth pairing needed)",
    )
    ap.add_argument(
        "--basic-bin",
        type=int,
        metavar="BIN",
        help="basic processing (phase per RX): fixed range bin, like BIN_BEST (default: the page's best bin)",
    )
    ap.add_argument(
        "--basic-rx",
        type=int,
        nargs="+",
        default=[1, 2, 3],
        metavar="RX",
        help="basic processing: antennas to show, like RX_LIST (default 1 2 3)",
    )
    ap.add_argument(
        "--basic-band",
        type=float,
        nargs=2,
        default=list(bt.PULSE_BAND),
        metavar=("LO", "HI"),
        help="basic processing: Butterworth band-pass edges in Hz (default 0.75 5)",
    )
    ap.add_argument("--basic-order", type=int, default=4, help="basic processing: Butterworth order (default 4)")
    ap.add_argument(
        "--board",
        type=int,
        nargs="?",
        const=12,
        metavar="SECONDS",
        help="our PCB (firmware_v2) near-live: repeat SECONDS-long radar recordings (default 12) and "
        "read each back over USB; the page runs one cycle behind",
    )
    ap.add_argument(
        "--preset",
        choices=sorted(PRESETS),
        default="board",
        help="eval-kit radar settings: board = firmware_v2 (IF 18 dB, high-pass 20 kHz), "
        "gui = Radar Fusion GUI recording (IF 23 dB, high-pass 80 kHz)",
    )
    ap.add_argument("--chirps", type=int, help="chirps per frame (preset: 4)")
    ap.add_argument("--prt", type=float, help="chirp repetition time, s")
    ap.add_argument("--frame-ms", type=float, help="frame repetition time, ms (preset: 5 = 200 frames/s)")
    ap.add_argument("--if-gain", type=int, help="IF gain, dB")
    ap.add_argument("--hp", type=int, help="high-pass cutoff, Hz")
    ap.add_argument("--tx-power", type=int, help="TX power level 0..31")
    ap.add_argument("--com", help="eval kit's serial port, e.g. COM6 (default: the first kit found)")
    ap.add_argument("--win", type=float, default=12.0, help="analysis window, s (default 12)")
    ap.add_argument("--update", type=float, default=0.5, help="seconds between readings (default 0.5)")
    ap.add_argument(
        "--bins", type=bt.parse_bins, default=bt.parse_bins("1-6"), help="range bins to score (default 1-6)"
    )
    ap.add_argument("--refl-bins", type=bt.parse_span, default=(9, 100), help="reflector search bins (default 9-100)")
    ap.add_argument("--noise-band", help="noise band LO-HI in Hz (default 20-90 at 200 frames/s)")
    ap.add_argument(
        "--cal",
        help="RX calibration file (default: host/beamform_cal_evalkit.json for the eval kit and "
        "its recordings, host/beamform_cal.json for our board's captures)",
    )
    ap.add_argument("--no-cal", action="store_true", help="ignore the calibration file")
    ap.add_argument("--port", type=int, default=PORT, help=f"web page port (default {PORT})")
    ap.add_argument("--no-browser", action="store_true", help="do not open the browser")
    ap.add_argument("--check", action="store_true", help="eval kit: SDK, board and frame-rate check, then exit")
    ap.add_argument("--find-sdk", action="store_true", help="look for the Radar SDK wheel and installer")
    ap.add_argument("--selftest", action="store_true", help="synthetic check (no radar needed)")
    return ap


def shape_from(opt):
    """Eval-kit radar settings: the --preset, with any of --chirps, --prt, --frame-ms, --if-gain, --hp, --tx-power."""
    s = dict(PRESETS[opt.preset])
    for key, val in (
        ("num_chirps_per_frame", opt.chirps),
        ("chirp_repetition_time_s", opt.prt),
        ("frame_repetition_time_s", opt.frame_ms / 1e3 if opt.frame_ms else None),
        ("if_gain_dB", opt.if_gain),
        ("hp_cutoff_Hz", opt.hp),
        ("tx_power_level", opt.tx_power),
    ):
        if val is not None:
            s[key] = val
    return s


def find_sdk_cmd():
    """--find-sdk: say where ifxradarsdk is installed, or how to install it. Returns the exit code."""
    try:
        import ifxradarsdk

        print(f"ifxradarsdk is installed in this Python: {os.path.dirname(ifxradarsdk.__file__)}")
        print("next:  python host/beamform_live.py --check")
        return 0
    except ImportError:
        pass
    print(sdk_help("ifxradarsdk is not installed in " + sys.executable))
    return 1


def main():
    """Parse the options, open the source, and run the engine, the source thread and the web page until Ctrl+C."""
    try:
        sys.stdout.reconfigure(errors="replace")
    except AttributeError:
        pass
    ap = build_parser()
    opt = ap.parse_args()
    if opt.selftest:
        sys.exit(selftest())
    if opt.find_sdk:
        sys.exit(find_sdk_cmd())
    if opt.win < 4.0 or opt.update <= 0:
        ap.error("--win must be at least 4 s and --update above 0")
    if opt.replay:
        src = ReplaySource(opt.replay, opt.speed)
        default_cal = bt.DEFAULT_CAL if src.from_board() else CAL_EVALKIT
    elif opt.stream:
        src = BoardStreamSource()
        default_cal = bt.DEFAULT_CAL
    elif opt.board:
        if not 7 <= opt.board <= 120:
            ap.error("--board SECONDS must be 7..120 (the window needs 6 s)")
        src = BoardLoopSource(opt.board)
        default_cal = bt.DEFAULT_CAL
    else:
        src = EvalKitSource(shape_from(opt), com=opt.com)
        default_cal = CAL_EVALKIT
        if opt.check:
            sys.exit(src.check())
    info = src.open()
    eng = Engine(info, opt, opt.cal or default_cal)
    if opt.h10:
        eng.h10 = H10Live(
            opt.h10, csv_path=os.path.join(eng.marks_dir, f"h10_rr_{eng.session}.csv"), ecg=not opt.h10_no_ecg
        ).start()
    stop = threading.Event()

    def source_thread():
        """Run the source; if it stops, the reason is shown on the page and printed."""
        try:
            src.run(eng.push, eng.gap, stop)
        except (Exception, SystemExit) as e:  # noqa: BLE001 - shown on the page and here
            eng.error = f"radar stopped: {type(e).__name__}: {e}"
            print("   " + eng.error)

    server = start_server(eng, opt.port)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"source:      {info['desc']}")
    print(f"settings:    {eng.settings_text()}")
    print(
        f"calibration: {eng.cal_text() or 'none (' + os.path.basename(eng.cal_path) + ' not found) - angles include the RX phase offsets'}"
    )
    print(f"live page:   {url}   (Ctrl+C here to stop)")
    threads = [
        threading.Thread(target=source_thread, daemon=True),
        threading.Thread(target=eng.loop, args=(stop,), daemon=True),
    ]
    for t in threads:
        t.start()
    if not opt.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        print("stopping")
    finally:
        stop.set()
        server.server_close()
        for t in threads:
            t.join(timeout=3.0)
        src.close()
        if eng.marks:
            eng.save_marks()
            print(f"marks: {os.path.join(eng.marks_dir, 'marks_' + eng.session)}.csv / .json")


# ----------------------------------------------------------------------------------------------- self-test


class ErrorFifoOverflow(Exception):
    """Stands in for the SDK's FIFO-overflow error in the self-test."""


def fake_sdk(frames):
    """A stand-in for ifxradarsdk's DeviceFmcw (the 3.x calls this tool uses), serving the given frames."""

    class Chirp:
        """Stand-in for FmcwSequenceChirp: keeps its keyword arguments."""

        def __init__(self, **kw):
            self.kw = kw

    class Cfg:
        """Stand-in for FmcwSimpleSequenceConfig: keeps its keyword arguments."""

        def __init__(self, **kw):
            self.kw = kw

    class Dev:
        """Stand-in for DeviceFmcw; class attributes log, cfg and seq record what the reader did."""

        log = []

        def __init__(self):
            self.i = 0

        def __enter__(self):
            return self

        def __exit__(self, *a):
            Dev.log.append("exit")

        def get_sensor_type(self):
            return "BGT60TR13C (stand-in)"

        def get_board_uuid(self):
            return "0"

        def get_firmware_information(self):
            return {"version": "stand-in"}

        def create_simple_sequence(self, cfg):
            Dev.cfg = cfg
            return ("sequence", cfg)

        def set_acquisition_sequence(self, seq):
            Dev.seq = seq

        def stop_acquisition(self):
            Dev.log.append("stop")

        def start_acquisition(self):
            Dev.log.append("start")

        def get_next_frame(self, timeout_ms=None):
            """Next frame in the SDK's -1..1 scale; raises one FIFO overflow at frame 100."""
            if self.i == 100 and "overflow" not in Dev.log:
                Dev.log.append("overflow")
                raise ErrorFifoOverflow("FIFO overflow")
            f = frames[self.i % len(frames)]
            self.i += 1
            return [f.astype(np.float32) * np.float32(2.0 / 4095.0) - np.float32(1.0)]  # ifxradarsdk 3.6.4 scale

    return Dev, Cfg, Chirp, "stand-in 0.0"


def feed(eng, radar, batch=40):
    """Push radar frames into the engine in batches of `batch` frames (self-test helper)."""
    for a in range(0, len(radar), batch):
        eng.push(radar[a : a + batch])


def selftest():
    """Synthetic self-test of the analysis, recording, eval-kit reader, replay, web server and helpers.

    Uses bt.synth_radar data and a temporary folder (removed at the end); needs no radar.

    Returns:
        0 if every check passed, else 1.
    """
    checks = []

    def check(name, good, detail):
        """Record one check and print its PASS/FAIL line."""
        checks.append(bool(good))
        print(f"  {'PASS' if good else 'FAIL'}  {name}: {detail}")

    print("beamform_live self-test (synthetic data; no radar needed, nothing in captures/ is touched)")
    tmp = tempfile.mkdtemp(prefix="bflive_selftest_")
    try:
        opt = build_parser().parse_args(["--no-browser"])
        S = bt.SYN
        bin_m = bt.C0 / (2 * (S["f1"] - S["f0"]))
        shape = {
            "start_frequency_Hz": S["f0"],
            "end_frequency_Hz": S["f1"],
            "sample_rate_Hz": S["fs_adc"],
            "num_samples_per_chirp": 256,
            "num_chirps_per_frame": 4,
            "chirp_repetition_time_s": S["chirp_s"],
            "frame_repetition_time_s": 0.005,
            "if_gain_dB": 18,
            "hp_cutoff_Hz": 20000,
            "aaf_cutoff_Hz": 500000,
            "tx_power_level": 10,
            "rx_antennas": [1, 2, 3],
        }
        info = {
            "fs": 200.0,
            "chirps": 4,
            "samples": 256,
            "f0": S["f0"],
            "f1": S["f1"],
            "kind": "selftest",
            "desc": "synthetic",
            "shape": shape,
            "meta": {},
        }
        offs, gains = (40.0, -65.0, 0.0), (1.1, 0.9, 1.0)
        leak = {"r_m": 0.3 * bin_m, "uA": 0.0, "uB": 0.0, "amp": 800.0}
        eng = Engine(info, opt, os.path.join(tmp, "cal.json"), out_dir=tmp, marks_dir=os.path.join(tmp, "marks"))

        # reflector mode and calibration
        eng.set_mode("reflector")
        feed(
            eng,
            bt.synth_radar(
                3, [leak, {"r_m": 11 * bin_m, "uA": 0.0, "uB": 0.0, "amp": 300.0}], offs, gains, 8.0, seed=4
            ),
        )
        eng.analyse_reflector()
        r = eng.refl
        check("reflector found", r["bin"] == 11, f"bin {r['bin']}, {r['peak_over_median_db']:.1f} dB over the median")
        check(
            "RX phase offsets",
            abs(r["phase_A_deg"] - 40) < 1 and abs(r["phase_B_deg"] + 65) < 1,
            f"A {r['phase_A_deg']:+.2f} (true +40), B {r['phase_B_deg']:+.2f} (true -65)",
        )
        ok, msg = eng.save_calibration()
        check("calibration saved and loaded", ok and eng.cal is not None, msg)
        eng.reset()
        uA, uB = 0.5, math.sin(math.radians(-15))
        feed(
            eng,
            bt.synth_radar(3, [leak, {"r_m": 11 * bin_m, "uA": uA, "uB": uB, "amp": 300.0}], offs, gains, 8.0, seed=5),
        )
        eng.analyse_reflector()
        aa = eng.refl["angle_after_cal_deg"]
        check(
            "reflector angle after calibration",
            abs(aa["A"] - 30) < 1 and abs(aa["B"] + 15) < 1,
            f"A {aa['A']:+.2f} (true +30), B {aa['B']:+.2f} (true -15)",
        )

        # wrist mode: the same synthetic wrist as beamform_test's self-test, 14 s
        eng.set_mode("wrist")
        eng.reset()
        pA, pB = 0.17, -0.26
        moving = {
            "r_m": 2 * bin_m,
            "uA": pA,
            "uB": pB,
            "amp": 150.0,
            "disp": lambda t: bt.pulse_wave(t) + 150e-6 * np.sin(2 * np.pi * 0.25 * t),
        }
        static = {"r_m": 2 * bin_m, "uA": -0.35, "uB": 0.25, "amp": 600.0}
        radar = bt.synth_radar(14, [leak, static, moving], offs, gains, 15.0, seed=6)
        ok, msg = eng.start_record(8, "selftest")
        check("recording starts", ok, msg)
        feed(eng, radar[:1000])
        eng.analyse_wrist()
        check(
            "no score before 6 s",
            eng.result["collecting"],
            f"{eng.result['have_s']:.1f} of {eng.result['need_s']:.0f} s",
        )
        feed(eng, radar[1000:])
        eng.analyse_wrist()
        s = eng.result["summary"]
        tA, tB = bt.u_to_deg(pA), bt.u_to_deg(pB)
        check("best bin", s["best_bin"] == 2, f"bin {s['best_bin']} (true 2)")
        check(
            "pulse angle (calibrated)",
            abs(s["pulse_A_deg"] - tA) < 2.5 and abs(s["pulse_B_deg"] - tB) < 2.5,
            f"A {s['pulse_A_deg']:+.2f} (true {tA:+.2f}), B {s['pulse_B_deg']:+.2f} (true {tB:+.2f})",
        )
        g_exp = float(bt.db(sum(v * v for v in gains) / max(gains) ** 2))
        check(
            "beam gain",
            abs(s["beam_cv_db"] - s["best_rx_db"] - g_exp) < 1.5,
            f"{s['beam_cv_db'] - s['best_rx_db']:+.2f} dB over {s['best_rx']} (expected {g_exp:+.2f})",
        )
        check("heart rate", abs(s["hr_bpm"] - 72) < 3, f"{s['hr_bpm']:.1f} bpm (true 72)")
        c = eng.result["chirps"]
        check(
            "chirp diagnostics",
            abs(c["gain_db"] - 6.02) < 1.5
            and abs(c["frame_noise_excess_db"]) < 1.0
            and abs(c["far_avg_gain_db"] - 6.02) < 1.0,
            f"averaging {c['gain_db']:+.2f} dB, frame-level {c['frame_noise_excess_db']:+.2f} dB, "
            f"empty bin {c['far_avg_gain_db']:.2f} dB (white noise: +6.02, 0, 6.02)",
        )
        ok, msg = eng.add_mark("P1")
        mfiles = [p for p in os.listdir(os.path.join(tmp, "marks"))] if ok else []
        check("mark saved", ok and len(eng.marks) == 1 and len(mfiles) == 2, f"{msg}; files {sorted(mfiles)}")
        json.loads(eng.state())
        t0 = time.time()
        while not eng.saved and time.time() - t0 < 15:
            time.sleep(0.05)
        if eng.saved:
            cap = bt.Capture(eng.saved[-1]["path"])
            dt = np.diff(cap.t_us)
            check(
                "recording = our capture format",
                cap.radar.shape == (1600, 3, 4, 256)
                and np.all(dt == 5000)
                and np.array_equal(np.asarray(cap.radar), radar[:1600]),
                f"{cap.radar.shape}, frame step {int(dt.min())}-{int(dt.max())} us, data identical",
            )
            res2, _ = bt.analyze_wrist(cap, bt.build_parser().parse_args([]), None)
            check("beamform_test reads the recording", res2["best_bin"] == 2, f"best bin {res2['best_bin']}")
        else:
            check("recording = our capture format", False, "not saved within 15 s")
        eng.gap("test")
        check("frame gap restarts the window", eng.n_valid == 0 and eng.gaps == 1, f"gaps {eng.gaps}")

        # web server
        feed(eng, radar)
        eng.analyse_wrist()
        srv = start_server(eng, 0)
        th = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        th.start()
        base = f"http://127.0.0.1:{srv.server_address[1]}"
        try:
            page = urllib.request.urlopen(base + "/", timeout=5).read().decode("utf-8")
            st = json.loads(urllib.request.urlopen(base + "/state", timeout=5).read())

            def post(path, body, header=True):
                """POST body as JSON (with the X-Live header unless header=False); returns (HTTP status, None)."""
                req = urllib.request.Request(
                    base + path,
                    data=json.dumps(body).encode(),
                    method="POST",
                    headers={"Content-Type": "application/json", **({"X-Live": "1"} if header else {})},
                )
                try:
                    return urllib.request.urlopen(req, timeout=5).status, None
                except urllib.error.HTTPError as e:
                    return e.code, None

            code_bad, _ = post("/mark", {"label": "x"}, header=False)
            code_ok, _ = post("/mark", {"label": "P2"})
            check(
                "web page and state",
                "<html" in page and st["mode"] == "wrist" and st["result"]["summary"]["best_bin"] == 2,
                f"page {len(page)} bytes, state has the reading",
            )
            check(
                "POST guard",
                code_bad == 403 and code_ok == 200 and len(eng.marks) == 2,
                f"without header {code_bad}, with header {code_ok}, marks {len(eng.marks)}",
            )
        finally:
            srv.shutdown()
            srv.server_close()

        # eval-kit reader against a stand-in for the SDK
        sdk = fake_sdk(radar[:400])
        src = EvalKitSource(PRESETS["board"], sdk=sdk)
        info2 = src.open()
        got, gaps, stop = [], [], threading.Event()

        def push(a):
            """Collect the frames; stop the reader after 300."""
            got.append(np.array(a))
            if sum(len(x) for x in got) >= 300:
                stop.set()

        src.run(push, gaps.append, stop)
        src.close()
        allf = np.concatenate(got)
        check(
            "eval-kit reader",
            info2["chirps"] == 4
            and info2["samples"] == 256
            and len(gaps) == 1
            and "start" in sdk[0].log
            and np.array_equal(allf[:100], radar[:100])
            and np.array_equal(allf[100:300], radar[100:300]),
            f"{len(allf)} frames, codes identical, overflow -> {len(gaps)} gap + restart",
        )
        codes = radar[:20].astype(np.float64)
        ok_scales = (
            src.scale == "signed"
            and np.array_equal(to_u16(codes / 4095.0, detect_scale(codes / 4095.0)), radar[:20])
            and np.array_equal(to_u16(radar[:20], detect_scale(radar[:20])), radar[:20])
        )
        check(
            "SDK data scales",
            ok_scales,
            f"kit reader saw '{src.scale}' (-1..1); 0..1 and raw codes also convert exactly",
        )
        ch = sdk[0].cfg.kw["chirp"].kw
        check(
            "eval-kit settings",
            sdk[0].cfg.kw["num_chirps"] == 4
            and ch["if_gain_dB"] == 18
            and ch["hp_cutoff_Hz"] == 20000
            and ch["rx_mask"] == 7,
            f"{sdk[0].cfg.kw['num_chirps']} chirps, "
            f"IF {ch['if_gain_dB']} dB, HP {ch['hp_cutoff_Hz']} Hz, RX mask {ch['rx_mask']}",
        )

        # replay source
        rp = os.path.join(tmp, "replay_cap")
        bt.write_capture(rp, radar[:400], 200.0)
        rs = ReplaySource(rp, speed=20.0)
        n_rep, stop2 = [0], threading.Event()

        def push2(a):
            n_rep[0] += len(a)

        th2 = threading.Thread(target=rs.run, args=(push2, lambda m: None, stop2), daemon=True)
        th2.start()
        time.sleep(0.5)
        stop2.set()
        th2.join(2)
        check(
            "replay source",
            800 <= n_rep[0] <= 2600 and rs.open()["fs"] == 200.0,
            f"{n_rep[0]} frames in 0.5 s at 20x (about 2000)",
        )
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    # team's basic pipeline: Butterworth design, beat regularity, clean gate, ranking
    fs_q = 200.0
    sos = butter_bandpass_sos(4, 0.75, 5.0, fs_q)
    zc = np.exp(1j * 2 * np.pi * np.array([0.75, 5.0, 2.0]) / fs_q)
    hq = np.abs(
        np.prod([(s_[0] + s_[1] / zc + s_[2] / zc**2) / (1 + s_[4] / zc + s_[5] / zc**2) for s_ in sos], axis=0)
    )
    check(
        "Butterworth band-pass",
        np.allclose(hq[:2], 1 / math.sqrt(2), atol=1e-6) and hq[2] > 0.99,
        f"|H| {hq[0]:.4f} / {hq[1]:.4f} at the edges, {hq[2]:.4f} at 2 Hz",
    )
    tq = np.arange(int(12 * fs_q)) / fs_q
    beat = np.sin(2 * np.pi * 1.25 * tq) + 0.4 * np.sin(2 * np.pi * 2.5 * tq + 1.0)  # 75 bpm with a harmonic
    rng_q = np.random.default_rng(7)
    yb = sosfiltfilt(sos, (beat + 0.3 * rng_q.standard_normal(len(tq)))[:, None], 600)[:, 0]
    yn = sosfiltfilt(sos, rng_q.standard_normal(len(tq))[:, None], 600)[:, 0]
    ym = yb.copy()
    ym[1000:1200] += 12 * np.hanning(200)  # a movement
    qb, qn, qm = pulse_quality(yb, fs_q), pulse_quality(yn, fs_q), pulse_quality(ym, fs_q)
    check(
        "beat regularity",
        qb["clean"]
        and abs(qb["hr_bpm"] - 75) < 1.5
        and not qn["clean"]
        and qn["reg"] < 0.5
        and not qm["clean"]
        and "movement" in qm["why"],
        f"pulse {qb['reg']:.2f} at {qb['hr_bpm']:.1f} bpm clean; noise {qn['reg']:.2f} ({qn['why']}); "
        f"with a movement: {qm['why']}",
    )
    mk = [
        {"n": 1, "q_reg": 0.95, "q_clean": False},
        {"n": 2, "q_reg": 0.7, "q_clean": True},
        {"n": 3, "q_reg": 0.8, "q_clean": True},
    ]
    check(
        "ranking",
        rank_best(mk)["n"] == 3 and rank_best(mk[:1]) is None,
        "best = most regular clean reading; unclean readings are never best",
    )

    # next-move advice: hold still / search / save / better / worse / same / good, and the angle hint
    def rd(t, reg, clean=True, A=0.0, B=0.0, cal=True, **kw):
        """A reading summary for move_advice (beam score 20 dB, coherence 0.9 on both pairs)."""
        return dict(
            {
                "t": t,
                "q_reg": reg,
                "q_clean": clean,
                "q_why": "" if clean else "irregular",
                "calibrated": cal,
                "beam_cv_db": 20.0,
                "pulse_A_deg": A,
                "pulse_B_deg": B,
                "coh_A": 0.9,
                "coh_B": 0.9,
            },
            **kw,
        )

    P1 = dict(rd(10, 0.70, A=25.0), n=1, label="P1")
    P2 = dict(rd(30, 0.80), n=2, label="P2")
    st_ = {
        name: move_advice(*args)["state"]
        for name, args in {
            "wait": (None, 3.0, 12.0, [], -1.0),
            "search": (rd(40, 0.3, clean=False), 12.0, 12.0, [P1], 35.0),
            "save": (rd(40, 0.7), 12.0, 12.0, [], 35.0),
            "better": (rd(40, 0.9), 12.0, 12.0, [P1], 35.0),
            "worse": (rd(40, 0.5), 12.0, 12.0, [P1], 35.0),
            "same": (rd(40, 0.72), 12.0, 12.0, [P1], 35.0),
            "good": (rd(40, 0.8), 12.0, 12.0, [P1, P2], 20.0),
            "saved": (rd(40, 0.8, A=20.0), 12.0, 12.0, [P1, dict(P2, pulse_A_deg=20.0)], 20.0),
        }.items()
    }
    hint = move_advice(rd(40, 0.8, A=8.0), 12.0, 12.0, [P1], 35.0)["lines"]
    nocal = move_advice(rd(40, 0.8, cal=False), 12.0, 12.0, [P1], 35.0)["lines"]
    check(
        "next-move advice",
        all(k == v for k, v in st_.items())
        and any("25° → 8° since P1: the last move centred it" in x for x in hint)
        and any("no reflector calibration" in x for x in nocal),
        ", ".join(f"{k}->{v}" for k, v in st_.items()),
    )

    # H10 reference: window heart rate from R-R arrivals, and the agreement gate in basic()
    h = H10Live()
    t_h = time.time()
    for i in range(15):
        h.rr.append((t_h - 12 + i * 0.8, 800.0))
    hr_w = h.window_hr(12.0, now=t_h)
    info_q = {
        "fs": fs_q,
        "chirps": 1,
        "samples": 256,
        "f0": 58e9,
        "f1": 63.5e9,
        "shape": {},
        "kind": "replay",
        "desc": "selftest",
        "meta": {},
    }
    eng_q = Engine(
        info_q,
        build_parser().parse_args(["--basic-bin", "1"]),
        "none.json",
        out_dir=tempfile.gettempdir(),
        marks_dir=tempfile.gettempdir(),
    )
    ph_q = 0.01 * (np.sin(2 * np.pi * 1.25 * tq) + 0.4 * np.sin(2 * np.pi * 2.5 * tq + 1))
    Xq = np.zeros((len(tq), 3, 1, len(eng_q.bins)), complex)
    for r_ in range(3):
        Xq[:, r_, 0, eng_q.col[1]] = 100 * np.exp(1j * (0.5 * r_ + ph_q)) + 0.05 * rng_q.standard_normal(len(tq))
    g_ok = eng_q.basic(Xq, 1, 1600, 4, 76.0)
    g_bad = eng_q.basic(Xq, 1, 1600, 4, 95.0)
    q_ok, q_bad = g_ok["quality"][g_ok["best"]], g_bad["quality"][g_bad["best"]]
    st_box = []
    th_st = threading.Thread(target=lambda: st_box.append(h.state()), daemon=True)
    th_st.start()
    th_st.join(2)  # a lock taken twice would hang here
    check(
        "H10 reference",
        hr_w is not None
        and abs(hr_w - 75.0) < 0.1
        and H10Live().window_hr(12) is None
        and bool(st_box)
        and "hr_12s" in st_box[0]
        and q_ok["clean"]
        and not q_bad["clean"]
        and "H10 95" in q_bad["why"],
        f"window HR {hr_w:.1f} bpm from R-R; radar {q_ok['hr_bpm']:.1f} bpm clean with H10 76, "
        f"rejected with H10 95 ({q_bad['why']})",
    )
    n_bad = checks.count(False)
    print(f"self-test: {len(checks) - n_bad} passed, {n_bad} failed")
    return 1 if n_bad else 0


if __name__ == "__main__":
    main()
