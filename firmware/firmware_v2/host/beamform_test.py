#!/usr/bin/env python3
"""Beamforming and placement test for the BGT60TR13C on the firmware_v2 board (numpy only).

A device check, not study data. For one recording it reports:
  * which RX antenna and which near range bin carry the strongest pulse,
  * how much the three antennas gain when they are combined (a steered beam and the max-SNR beam),
  * the arrival angle on the two antenna pairs - a placement indicator; Vysotskaya et al. 2023
    (Sensors 23, 4111) accept a placement when the angle is within +-10 deg,
  * how much averaging the chirps of a frame gains,
  * the heart rate from the best beam's pulse waveform (band-pass, main I/Q axis, no circle fit), and the
    pulse displacement (um) with the paper's circle-fit steps. The um size is flagged when the per-second
    fits disagree; at the wrist they usually do (2026-12-12).

Antenna layout (the paper's description of the BGT60TR13C, its Fig. 13 - confirm it on our board with
the reflector test): TX upper-left, RX1 upper-right, RX2 lower-left, RX3 lower-right (corner of the L).
  pair A = RX1 vs RX3 (the paper's pair), pair B = RX2 vs RX3, spacing assumed lambda/2.
An angle means something only after the reflector calibration (it measures the RX phase offsets);
without it the angles include those offsets. The wrist is in the near field of the array, so the
angle is a placement indicator, not a geometric angle. Procedure: docs/beamforming_test.md.

Pulse-band SNR (this tool's own simple metric): mean power spectral density with |f| in 0.75-5 Hz
divided by the mean PSD in a noise band (default 20-90 Hz at 200 frames/s), in dB.

Usage (from firmware_v2):
  python host/beamform_test.py CAPTURE [CAPTURE ...]             wrist analysis, a report for each
  python host/beamform_test.py --reflector CAPTURE [--save-cal]   reflector check / RX phase calibration
  python host/beamform_test.py --selftest                         synthetic end-to-end check
A CAPTURE is a capture folder or any folder above one (session rounds are found). Reports go to
captures/beamform/ (HTML + JSON); the capture folders are not changed.
"""

import argparse
import datetime
import glob
import html
import json
import math
import os
import shutil
import sys
import tempfile

import numpy as np

HOST = os.path.dirname(os.path.abspath(__file__))
FW2 = os.path.dirname(HOST)
DEFAULT_OUT = os.path.join(FW2, "captures", "beamform")
DEFAULT_CAL = os.path.join(HOST, "beamform_cal.json")
C0 = 299792458.0
PULSE_BAND = (0.75, 5.0)  # Hz, the paper's band-pass
HR_BAND = (0.75, 3.5)  # Hz = 45-210 bpm
RX_NAMES = ("RX1", "RX2", "RX3")
PAIRS = (("A", 0, 2), ("B", 1, 2))  # (pair, other, reference): A = RX1 vs RX3, B = RX2 vs RX3
D_LAMBDA = 0.5  # assumed RX spacing in wavelengths
ANGLE_OK_DEG = 10.0  # the paper's placement rule
MOTION_DPS = 1.0  # gyro RMS above this marks a window as moving: about twice the still-arm level
# (0.4-0.6 deg/s worn and still, 0.15 deg/s on the table, rehearsals 2026-12-11)
ARTIFACT_X = 4.0  # spectrum segments with pulse-band power over 4x the median are left out
FIT_WINDOWS = 30  # circle fits averaged (the paper: the last 30)
FAR_BIN = 40  # about 1.1 m: an empty bin where receiver noise should dominate


# ----------------------------------------------------------------------------------------------- helpers


def db(x):
    """Power ratio in dB, 10 log10(x), with x floored at 1e-30."""
    return 10.0 * np.log10(np.maximum(np.asarray(x, dtype=float), 1e-30))


def wrap(p):
    """Wrap phases (rad) to [-pi, pi)."""
    return (np.asarray(p) + np.pi) % (2 * np.pi) - np.pi


def u_to_deg(u):
    """Angle in degrees of a direction cosine u (arcsin, with u clipped to [-1, 1])."""
    return float(np.degrees(np.arcsin(np.clip(u, -1.0, 1.0))))


def pair_u(M, o, r):
    """Direction cosine from the phase of M[other, ref] = E[x_other conj(x_ref)]."""
    return float(wrap(np.angle(M[o, r])) / (2 * np.pi * D_LAMBDA))


def quad(w, M):
    """Real part of the quadratic form w^H M w (the power of beam w for the covariance M)."""
    return float(np.real(np.conj(w) @ M @ w))


def hann(n):
    """Periodic Hann window (its spectrum is zero at every integer bin offset >= 2)."""
    return 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)


def detrend(x):
    """Remove a least-squares line along the last axis (real or complex)."""
    n = x.shape[-1]
    t = np.arange(n) - (n - 1) / 2.0
    x = x - x.mean(axis=-1, keepdims=True)
    return x - (x * t).sum(axis=-1, keepdims=True) / (t * t).sum() * t


def parse_bins(text):
    """Parse a range-bin list such as "1-6" or "1,3,5-7" (argparse type for --bins).

    Returns:
        Sorted list of the distinct bin indices.

    Raises:
        argparse.ArgumentTypeError: If the list is empty or has a negative bin.
    """
    out = set()
    for part in str(text).split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-", 1)
            out.update(range(int(a), int(b) + 1))
        elif part:
            out.add(int(part))
    if not out or min(out) < 0:
        raise argparse.ArgumentTypeError(f"bad bin list: {text}")
    return sorted(out)


def parse_span(text):
    """Parse "LO-HI" into a (lo, hi) pair of floats."""
    a, b = str(text).split("-", 1)
    return float(a), float(b)


def noise_band(fs, text=None):
    """Noise band of the pulse-band SNR.

    Args:
        fs: Frame rate, frames/s.
        text: "LO-HI" in Hz (--noise-band); default max(6, 0.1 fs) to 0.45 fs, i.e. 20-90 Hz at 200 frames/s.

    Returns:
        (lo, hi) in Hz.

    Raises:
        SystemExit: If the band does not lie above PULSE_BAND and below the Nyquist frequency.
    """
    lo, hi = parse_span(text) if text else (max(6.0, 0.1 * fs), 0.45 * fs)
    if not PULSE_BAND[1] < lo < hi <= fs / 2:
        raise SystemExit(
            f"noise band {lo:g}-{hi:g} Hz does not fit between {PULSE_BAND[1]} Hz and "
            f"the Nyquist frequency {fs / 2:.1f} Hz"
        )
    return lo, hi


# ----------------------------------------------------------------------------------------------- captures


def capture_label(path):
    """Report name of a capture: its path below the last "captures" folder joined with "__", else its folder name."""
    parts = os.path.normpath(os.path.abspath(path)).split(os.sep)
    if "captures" in parts[:-1]:
        k = len(parts) - 1 - parts[::-1].index("captures")
        return "__".join(parts[k + 1 :])
    return parts[-1]


def find_captures(paths):
    """Capture folders holding RadarIfxAvian_00/radar.npy, searched below each path.

    A path may hold wildcards ("captures/bfwrist_*"), so the same command works in PowerShell and bash. Folders
    named "beamform" (the report folder) are not searched.

    Returns:
        Sorted list of distinct capture folders (absolute paths).

    Raises:
        SystemExit: If a path matches no folder or no capture is found.
    """
    found, folders = [], []
    for p in paths:
        hits = [h for h in (sorted(glob.glob(p)) if any(ch in p for ch in "*?[") else [p]) if os.path.isdir(h)]
        if not hits:
            raise SystemExit(f"no folder matches: {p}")
        folders += hits
    for p in folders:
        for root, dirs, files in os.walk(os.path.abspath(p)):
            dirs.sort()
            if os.path.basename(root) == "RadarIfxAvian_00" and "radar.npy" in files:
                found.append(os.path.dirname(root))
                dirs[:] = []
            elif os.path.basename(root) == "beamform":
                dirs[:] = []
    if not found:
        raise SystemExit("no RadarIfxAvian_00/radar.npy under: " + ", ".join(paths))
    return sorted(set(found))


class Capture:
    """One capture folder: radar data, chirp settings, frame times and (if present) the gyro data.

    Attributes:
        path: Capture folder.
        label: Report name (capture_label).
        radar: RadarIfxAvian_00/radar.npy, memory-mapped, shape (frames, 3, chirps, samples).
        n_frames, n_chirps, n_samples: Dimensions of radar.
        f0, f1: Chirp start and end frequency, Hz.
        lam: Wavelength at the centre frequency, m.
        bin_m: Range per FFT bin, m.
        t_us: Frame times, us (radar_timestamps_us.npy, or made from the configured frame time).
        frame_s: Frame period, s (median of the timestamps, or the configured value).
        imu: (timestamps in us, gyro (N, 3) in deg/s) from Bmi270_00/, or None.
    """

    def __init__(self, path):
        """Load the capture at path.

        Raises:
            SystemExit: If radar.npy is not (frames, 3, chirps, samples) or the timestamps do not match the frames.
        """
        self.path = path
        self.label = capture_label(path)
        rd = os.path.join(path, "RadarIfxAvian_00")
        with open(os.path.join(rd, "config.json")) as fh:
            cfg = json.load(fh)["device_config"]["fmcw_single_shape"]
        self.radar = np.load(os.path.join(rd, "radar.npy"), mmap_mode="r")
        if self.radar.ndim != 4 or self.radar.shape[1] != 3:
            raise SystemExit(f"{self.label}: radar.npy shape {self.radar.shape}, expected (frames, 3, chirps, samples)")
        self.n_frames, _, self.n_chirps, self.n_samples = self.radar.shape
        self.f0, self.f1 = float(cfg["start_frequency_Hz"]), float(cfg["end_frequency_Hz"])
        self.lam = C0 / (0.5 * (self.f0 + self.f1))
        self.bin_m = C0 / (2 * (self.f1 - self.f0))  # range per FFT bin
        frame_cfg = float(cfg["frame_repetition_time_s"])
        ts = os.path.join(path, "radar_timestamps_us.npy")
        if os.path.exists(ts):
            self.t_us = np.load(ts).astype(np.int64)
            if len(self.t_us) != self.n_frames:
                raise SystemExit(f"{self.label}: {len(self.t_us)} timestamps for {self.n_frames} frames")
            self.frame_s = float(np.median(np.diff(self.t_us))) / 1e6 if self.n_frames > 1 else frame_cfg
        else:
            self.frame_s = frame_cfg
            self.t_us = np.round(np.arange(self.n_frames) * frame_cfg * 1e6).astype(np.int64)
        self.imu = None
        imd = os.path.join(path, "Bmi270_00")
        f_imu, f_its = os.path.join(imd, "imu.npy"), os.path.join(imd, "imu_timestamps_us.npy")
        if os.path.exists(f_imu) and os.path.exists(f_its):
            scale = 65.536  # gyro LSB per deg/s, used if config.json does not give gyr_lsb_per_dps
            try:
                with open(os.path.join(imd, "config.json")) as fh:
                    scale = float(json.load(fh)["gyr_lsb_per_dps"])
            except (OSError, KeyError, ValueError):
                pass
            imu, its = np.load(f_imu), np.load(f_its).astype(np.int64)
            n = min(len(imu), len(its))
            self.imu = (its[:n], imu[:n, 3:6].astype(np.float64) / scale)


def pick_segment(cap, t0=None, t1=None):
    """Longest gap-free run of frames inside [t0, t1] (s after the first frame).

    A gap is a frame interval longer than 1.5 frame periods.

    Returns:
        (i0, i1, gaps, fs): the frame slice [i0, i1), the number of gaps inside [t0, t1], and the frame rate of the
        run in frames/s.

    Raises:
        SystemExit: If fewer than two frames lie inside [t0, t1].
    """
    t = (cap.t_us - cap.t_us[0]) / 1e6
    sel = np.ones(cap.n_frames, bool)
    if t0 is not None:
        sel &= t >= t0
    if t1 is not None:
        sel &= t <= t1
    idx = np.flatnonzero(sel)
    if len(idx) < 2:
        raise SystemExit(f"{cap.label}: no radar frames in the chosen time range")
    jumps = np.flatnonzero(np.diff(cap.t_us[idx]) > 1.5 * cap.frame_s * 1e6)
    starts, ends = np.r_[0, jumps + 1], np.r_[jumps + 1, len(idx)]
    k = int(np.argmax(ends - starts))
    i0, i1 = int(idx[starts[k]]), int(idx[ends[k] - 1]) + 1
    fs = (i1 - i0 - 1) / ((cap.t_us[i1 - 1] - cap.t_us[i0]) / 1e6)
    return i0, i1, len(jumps), fs


# ----------------------------------------------------------------------------------------------- signal steps


def dft_matrix(n, bins):
    """x @ E = Hann-windowed DFT at the given bins, scaled so a sine of amplitude A on a bin reads |X| = A."""
    w = hann(n)
    E = np.exp(-2j * np.pi * np.outer(np.arange(n), np.asarray(bins, float)) / n) * (w * 2.0 / w.sum())[:, None]
    return E.astype(np.complex64)


def range_bins(radar, i0, i1, bins, mean_removal=True, chunk=2000):
    """Complex range-bin values (frames, rx, chirps, bins) of radar[i0:i1] (raw uint16 ADC frames).

    Args:
        radar: Raw frames (frames, rx, chirps, samples).
        i0, i1: Frame slice.
        bins: Range bins to compute (dft_matrix).
        mean_removal: Subtract each chirp's mean; if False, subtract 2048 only.
        chunk: Frames converted per block.
    """
    E = dft_matrix(radar.shape[-1], bins)
    out = np.empty((i1 - i0,) + radar.shape[1:3] + (len(bins),), np.complex64)
    for a in range(i0, i1, chunk):
        b = min(a + chunk, i1)
        x = np.asarray(radar[a:b], dtype=np.float32)
        x -= x.mean(axis=-1, keepdims=True) if mean_removal else np.float32(2048.0)
        out[a - i0 : b - i0] = x @ E
    return out


def seg_starts(N, nseg):
    """Start indices of the Welch segments: length nseg, 50 % overlap, within N samples."""
    return list(range(0, N - nseg + 1, max(1, nseg // 2)))


def starts_usable(starts, N, nseg):
    """Enough Welch segments left (at least 4, and some in each half for the two-fold check)."""
    return len(starts) >= 4 and any(s + nseg <= N // 2 for s in starts) and any(s >= N // 2 for s in starts)


def band_cov(x, fs, bands, seg_s, split=False, starts=None):
    """Band-averaged cross-spectral matrices of the channels x (M, N): for each band, the mean over the
    FFT bins with |f| inside it (Welch: Hann, 50 % overlap, line removed per segment), in units^2/Hz.
    split=True gives (first half, second half), each a list, for a two-fold check.
    starts: the segment starts to use (default all), e.g. only still, artifact-free segments."""
    M, N = x.shape
    nseg = min(N, int(round(seg_s * fs)))
    w = hann(nseg)
    f = np.abs(np.fft.fftfreq(nseg, 1.0 / fs))
    masks = [(f >= lo) & (f <= hi) for lo, hi in bands]
    if not all(m.any() for m in masks):
        raise SystemExit(f"a band has no FFT bins at {fs:.1f} frames/s with {nseg}-sample segments")
    acc = [[np.zeros((M, M), complex) for _ in bands] for _ in range(2)]
    cnt = [0, 0]
    for st in (seg_starts(N, nseg) if starts is None else starts):
        h = 0
        if split:
            if st + nseg <= N // 2:
                h = 0
            elif st >= N // 2:
                h = 1
            else:
                continue
        F = np.fft.fft(detrend(x[:, st : st + nseg]) * w, axis=1)
        for bi, m in enumerate(masks):
            Fb = F[:, m]
            acc[h][bi] += Fb @ Fb.conj().T / m.sum()
        cnt[h] += 1
    norm = fs * (w * w).sum()
    if split:
        if min(cnt) == 0:
            raise SystemExit("recording too short for the two-fold check")
        return tuple([a / (c * norm) for a in acc[h]] for h, c in enumerate(cnt))
    return [a / (cnt[0] * norm) for a in acc[0]]


def bandpass(x, fs, lo, hi, edge=0.25, pad_s=4.0):
    """Zero-phase FFT band-pass along the last axis (|f| in lo..hi, raised-cosine edges `edge` Hz wide),
    after line removal and mirror padding. Real or complex input."""
    x = detrend(np.asarray(x))
    n = x.shape[-1]
    p = max(1, min(int(pad_s * fs), n - 2))
    xp = np.concatenate([x[..., p:0:-1], x, x[..., -2 : -p - 2 : -1]], axis=-1)
    f = np.abs(np.fft.fftfreq(xp.shape[-1], 1.0 / fs))
    r = np.clip(np.minimum(f - (lo - edge / 2), (hi + edge / 2) - f) / edge, 0.0, 1.0)
    y = np.fft.ifft(np.fft.fft(xp, axis=-1) * (0.5 - 0.5 * np.cos(np.pi * r)), axis=-1)[..., p : p + n]
    return y if np.iscomplexobj(x) else y.real


def psd_real(x, fs, seg_s=16.0, keep=None):
    """Welch PSD of a real signal (4x zero padding).

    keep: still samples - only segments fully inside it are used (all segments if none are). Segments with power
    in HR_BAND over ARTIFACT_X x the median are left out (when at least 4 segments exist and 2 remain).

    Returns:
        (f, psd): frequencies in Hz (rfft grid) and the PSD at those frequencies.
    """
    n = len(x)
    nseg = min(n, int(round(seg_s * fs)))
    w = hann(nseg)
    nfft = 1 << int(math.ceil(math.log2(nseg)) + 2)
    f = np.fft.rfftfreq(nfft, 1.0 / fs)
    starts = seg_starts(n, nseg)
    if keep is not None and any(keep[s : s + nseg].all() for s in starts):
        starts = [s for s in starts if keep[s : s + nseg].all()]
    specs = [np.abs(np.fft.rfft(detrend(x[s : s + nseg]) * w, nfft)) ** 2 for s in starts]
    if len(specs) >= 4:
        hb = (f >= HR_BAND[0]) & (f <= HR_BAND[1])
        pw = np.array([sp[hb].sum() for sp in specs])
        sel = [sp for sp, p in zip(specs, pw) if p <= ARTIFACT_X * np.median(pw)]
        if len(sel) >= 2:
            specs = sel
    return f, np.mean(specs, axis=0) / (fs * (w * w).sum())


def hr_from_psd(f, p, band=HR_BAND):
    """Spectral peak in the band (bpm, parabolic refinement) and its height over the band median (dB)."""
    idx = np.flatnonzero((f >= band[0]) & (f <= band[1]))
    i = int(idx[np.argmax(p[idx])])
    a, b, c = np.log(p[i - 1] + 1e-30), np.log(p[i] + 1e-30), np.log(p[i + 1] + 1e-30)
    den = a - 2 * b + c
    delta = 0.5 * (a - c) / den if den < 0 else 0.0
    return 60.0 * (f[i] + delta * (f[1] - f[0])), float(db(p[i] / np.median(p[idx])))


# ----------------------------------------------------------------------------------------------- arrays


def steer2(u):
    """Two-element steering vectors [ref, other] (2, G) for direction cosines u."""
    u = np.asarray(u, float)
    return np.stack([np.ones_like(u, dtype=complex), np.exp(2j * np.pi * D_LAMBDA * u)])


def doa_spectra(R, u):
    """Spatial spectra of a 2x2 covariance ordered [ref, other]: Bartlett, MVDR, ESBM as in the paper's
    Algorithm 2 (w = R^-1 a_proj / (a^H R^-1 a), P = w^H R w, a_proj = signal-subspace projection of a)
    and the paper's Eq. 18 as printed (denominator a_proj^H R^-1 a_proj)."""
    a = steer2(u)
    Rl = R + 1e-9 * np.trace(R).real * np.eye(2)
    Ri = np.linalg.inv(Rl)
    _, V = np.linalg.eigh(Rl)
    es = V[:, -1:]
    ap = (es @ es.conj().T) @ a
    form = lambda A, M, B: np.einsum("ig,ij,jg->g", A.conj(), M, B).real  # A[:, g]^H M B[:, g] for every g
    aRa = form(a, Ri, a)
    w = (Ri @ ap) / aRa
    return {
        "bartlett": form(a, Rl, a) / 2.0,
        "mvdr": 1.0 / aRa,
        "esbm": form(w, Rl, w),
        "eq18": 1.0 / np.maximum(form(ap, Ri, ap), 1e-300),
    }


def das_grid(Sp, Sn, n=41):
    """Steered sum of RX1-RX3 over direction cosines (uA, uB) in [-1, 1]^2: pulse-band SNR (dB) of
    each beam, das[i, j] for uA = g[i], uB = g[j] (phase reference RX3)."""
    g = np.linspace(-1.0, 1.0, n)
    UA, UB = np.meshgrid(g, g, indexing="ij")
    W = np.stack([np.exp(2j * np.pi * D_LAMBDA * UA), np.exp(2j * np.pi * D_LAMBDA * UB), np.ones_like(UA, complex)])
    num = np.einsum("igh,ij,jgh->gh", W.conj(), Sp, W).real
    den = np.einsum("igh,ij,jgh->gh", W.conj(), Sn, W).real
    return g, db(num / den)


def maxsnr(Sp, Sn):
    """Weights w (unit norm, RX3 real) maximising (w^H Sp w) / (w^H Sn w), and that ratio."""
    m = len(Sn)
    L = np.linalg.cholesky(Sn + 1e-12 * np.trace(Sn).real / m * np.eye(m))
    Li = np.linalg.inv(L)
    M = Li @ Sp @ Li.conj().T
    ev, V = np.linalg.eigh((M + M.conj().T) / 2)
    w = Li.conj().T @ V[:, -1]
    w = w / np.linalg.norm(w)
    if m == 3:
        w = w * np.exp(-1j * np.angle(w[2]))
    return w, float(ev[-1])


def cross_val(half1, half2):
    """Max-SNR beam fitted on one half and measured on the other, both ways: mean SNR (dB)."""
    r = []
    for (pa, na), (pb, nb) in ((half1, half2), (half2, half1)):
        w, _ = maxsnr(pa, na)
        r.append(quad(w, pb) / quad(w, nb))
    return float(db(np.mean(r)))


# ----------------------------------------------------------------------------------------------- displacement


def taubin(x, y):
    """Chernov's Taubin circle fit (Newton; the paper's Algorithm 4): centre x, centre y, radius."""
    xm, ym = x.mean(), y.mean()
    X, Y = x - xm, y - ym
    Z = X * X + Y * Y
    Mxx, Myy, Mxy = (X * X).mean(), (Y * Y).mean(), (X * Y).mean()
    Mxz, Myz, Mzz = (X * Z).mean(), (Y * Z).mean(), (Z * Z).mean()
    Mz = Mxx + Myy
    cov = Mxx * Myy - Mxy * Mxy
    A3 = 4 * Mz
    A2 = -3 * Mz * Mz - Mzz
    A1 = Mzz * Mz + 4 * cov * Mz - Mxz * Mxz - Myz * Myz - Mz * Mz * Mz
    A0 = Mxz * Mxz * Myy + Myz * Myz * Mxx - Mzz * cov - 2 * Mxz * Myz * Mxy + Mz * Mz * cov
    xn, yn = 0.0, 1e20
    for it in range(20):
        yold = yn
        yn = A0 + xn * (A1 + xn * (A2 + xn * A3))
        if abs(yn) > abs(yold):
            xn = 0.0
            break
        xold = xn
        xn = xold - yn / (A1 + xn * (2 * A2 + 3 * xn * A3))
        if abs(xn - xold) <= 1e-12 * abs(xn):
            break
        if it == 19 or xn < 0:
            xn = 0.0
            break
    det = xn * xn - xn * Mz + cov
    cx = (Mxz * (Myy - xn) - Myz * Mxy) / det / 2
    cy = (Myz * (Mxx - xn) - Mxz * Mxy) / det / 2
    return cx + xm, cy + ym, math.sqrt(cx * cx + cy * cy + Mz)


def robust_p2p(d, fs, win_s=2.0):
    """Robust peak-to-peak size: median over win_s windows of the 95th minus the 5th percentile."""
    L = int(round(win_s * fs))
    m = len(d) // L
    seg = d[: m * L].reshape(m, L)
    return float(np.median(np.percentile(seg, 95, axis=1) - np.percentile(seg, 5, axis=1)))


def displacement(y, fs, lam, keep=None):
    """Pulse displacement with the paper's circle-fit steps.

    A Taubin circle fit per 1-s window, centre averaged over the last 30 fits (we take the median, so a nearly
    straight arc cannot throw it), phase = unwrapped angle about that centre, band-pass 0.75-5 Hz (zero-phase FFT
    filter here; the paper used a Butterworth), x lambda/(4 pi).

    Args:
        y: Complex slow-time signal of one channel or beam.
        fs: Frame rate, frames/s.
        lam: Wavelength, m.
        keep: Still samples, used for the spectrum (heart rate).

    Returns:
        Dict with the displacement (um), its robust p2p, the heart rate and peak height from its spectrum, the I/Q
        arc per second, the fitted radius, the spread of the fit centres relative to the radius, and the spectrum.
    """
    L = int(round(fs))
    nw = len(y) // L
    y = np.asarray(y[: nw * L], complex)
    sc = float(np.std(y)) or 1.0
    fits = np.full((nw, 3), np.nan)
    with np.errstate(all="ignore"):
        for k in range(nw):
            seg = y[k * L : (k + 1) * L] / sc
            r = taubin(seg.real.astype(float), seg.imag.astype(float))
            if all(np.isfinite(r)):
                fits[k] = r
    fits *= sc
    ph = np.empty(nw * L)
    for k in range(nw):
        f = fits[max(0, k - FIT_WINDOWS + 1) : k + 1]
        c = complex(np.nanmedian(f[:, 0]), np.nanmedian(f[:, 1])) if np.isfinite(f[:, 0]).any() else 0j
        ph[k * L : (k + 1) * L] = np.angle(y[k * L : (k + 1) * L] - c)
    ph = np.unwrap(ph)
    d_um = bandpass(ph, fs, *PULSE_BAND) * lam / (4 * np.pi) * 1e6
    f, p = psd_real(d_um, fs, seg_s=min(16.0, len(d_um) / fs / 2), keep=None if keep is None else keep[: len(d_um)])
    hr, prom = hr_from_psd(f, p)
    # How far apart the 1-s fits put the centre, relative to the radius. With a short, noisy arc the
    # centre is poorly defined, and so is the um scale (2026-12-12, eval kit at the wrist: 1-4x).
    cs = (fits[:, 0] + 1j * fits[:, 1])[np.isfinite(fits[:, 0])]
    rad = float(np.nanmedian(fits[:, 2])) if np.isfinite(fits[:, 2]).any() else float("nan")
    spread = float(np.std(cs)) / rad if len(cs) > 1 and rad > 0 else float("nan")
    return {
        "disp_um": d_um,
        "p2p_um": robust_p2p(d_um, fs),
        "hr_bpm": hr,
        "hr_peak_db": prom,
        "arc_deg_per_s": float(np.median(np.degrees(np.ptp(ph.reshape(nw, L), axis=1)))),
        "radius": rad,
        "centre_spread": spread,
        "f": f,
        "psd": p,
    }


def pulse_axis(y, fs, keep=None, prev=None):
    """The pulse waveform without a circle fit.

    Band-pass 0.75-5 Hz, then project the I/Q samples onto their main axis: a small phase swing moves the
    point along a short arc, which is almost a straight line. The result is in LSB; its sign follows `prev`
    (the previous axis), otherwise it is arbitrary. The heart rate comes from this waveform, so it does not
    depend on the circle fit, which at the wrist often cannot place the centre (see displacement's
    centre_spread).

    Args:
        y: Complex slow-time signal of one channel or beam.
        fs: Frame rate, frames/s.
        keep: Still samples, used for the axis (if more than fs of them) and the spectrum.
        prev: Previous axis, to keep the sign.

    Returns:
        Dict with the waveform, the axis, heart rate and peak height, robust p2p (LSB), the fraction of the band
        power on the axis, and the spectrum.
    """
    yb = bandpass(np.asarray(y), fs, *PULSE_BAND)
    Z = np.stack([yb.real, yb.imag])
    k = None if keep is None else keep[: Z.shape[1]]
    Zk = Z[:, k] if k is not None and k.sum() > fs else Z
    ev, V = np.linalg.eigh(Zk @ Zk.T / Zk.shape[1])
    v = V[:, -1]
    if prev is not None and float(v @ prev) < 0:
        v = -v
    s = v @ Z
    f, p = psd_real(s, fs, seg_s=min(16.0, len(s) / fs / 2), keep=k)
    hr, prom = hr_from_psd(f, p)
    return {
        "wave": s,
        "axis": v,
        "hr_bpm": hr,
        "hr_peak_db": prom,
        "p2p_lsb": robust_p2p(s, fs),
        "axis_frac": float(ev[-1] / max(float(ev.sum()), 1e-30)),
        "f": f,
        "psd": p,
    }


def motion_windows(cap, i0, n, win):
    """Gyro RMS (deg/s, bias removed) in each analysis window, or None without IMU data.

    Args:
        cap: Capture.
        i0: First frame of the analysed segment.
        n: Number of frames in the segment.
        win: Window length, frames.

    Returns:
        One value per full window (None for a window with fewer than 5 IMU samples), or None if the segment has
        fewer than 20 IMU samples or the capture has no IMU data.
    """
    if cap.imu is None:
        return None
    its, g = cap.imu
    sel = (its >= cap.t_us[i0]) & (its <= cap.t_us[i0 + n - 1])
    if sel.sum() < 20:
        return None
    bias = np.median(g[sel], axis=0)
    out = []
    for k in range(n // win):
        m = (its >= cap.t_us[i0 + k * win]) & (its <= cap.t_us[i0 + (k + 1) * win - 1])
        out.append(float(np.sqrt(np.mean(np.sum((g[m] - bias) ** 2, axis=1)))) if m.sum() >= 5 else None)
    return out


# ----------------------------------------------------------------------------------------------- wrist analysis


def bin_scores(x, fs, bands, seg_s, starts=None, keep=None):
    """Scores of one range bin; x = (3, n) chirp-averaged slow-time values of RX1-RX3.

    Returns:
        Dict with the per-RX pulse-band SNR, the best steered beam, the max-SNR beam (in-sample and
        cross-validated) and its weights, and per antenna pair the pulse-band angle, coherence and raw (static)
        angle. Keys starting with "_" hold arrays for later steps and are left out of the report.
    """
    Sp, Sn = band_cov(x, fs, bands, seg_s, starts=starts)
    w, lam = maxsnr(Sp, Sn)
    g, das = das_grid(Sp, Sn)
    ia, ib = np.unravel_index(int(np.argmax(das)), das.shape)
    xs = x if keep is None else x[:, keep]
    R = xs @ xs.conj().T / xs.shape[1]
    out = {
        "snr_rx_db": [float(v) for v in db(np.diag(Sp).real / np.diag(Sn).real)],
        "steered_db": float(das[ia, ib]),
        "steered_u": [float(g[ia]), float(g[ib])],
        "beam_db": float(db(lam)),
        "beam_cv_db": cross_val(*band_cov(x, fs, bands, seg_s, split=True, starts=starts)),
        "beam_weights": [[float(abs(v)), float(np.degrees(np.angle(v)))] for v in w],
        "_w": w,
        "_Sp": Sp,
        "_Sn": Sn,
        "_das": (g, das),
    }
    for name, o, r in PAIRS:
        out["pulse_" + name] = u_to_deg(pair_u(Sp, o, r))
        out["coh_" + name] = float(abs(Sp[o, r]) / np.sqrt(Sp[o, o].real * Sp[r, r].real))
        out["static_" + name] = u_to_deg(pair_u(R, o, r))
    return out


def analyze_wrist(cap, opt, cal):
    """Wrist analysis of one capture: range-bin scan, beams, angles, chirp test, per-window timeline and pulse.

    Args:
        cap: Capture to analyse.
        opt: Parsed command-line options (t0, t1, bins, noise_band, win, no_mean are used).
        cal: RX calibration from load_cal, or None.

    Returns:
        (res, charts): the result dict (printed by print_wrist, saved as JSON) and the chart data of the HTML report.

    Raises:
        SystemExit: With less than 6 s of gap-free radar data or no usable range bins.
    """
    i0, i1, n_gaps, fs = pick_segment(cap, opt.t0, opt.t1)
    n = i1 - i0
    dur = n / fs
    if dur < 6.0:
        raise SystemExit(f"{cap.label}: {dur:.1f} s of gap-free radar data; the test needs at least 6 s")
    notes = []
    if n_gaps:
        notes.append(f"{n_gaps} frame gap(s): analysed the longest gap-free part ({dur:.1f} s)")
    noise = noise_band(fs, opt.noise_band)
    bands = (PULSE_BAND, noise)
    seg_s = min(8.0, dur / 3.0)
    an_bins = [b for b in opt.bins if 0 < b < cap.n_samples // 2]
    if 0 in opt.bins:
        notes.append("bin 0 skipped: with a real-valued IF it has no phase")
    if not an_bins:
        raise SystemExit("no usable range bins")
    prof_bins = list(range(min(16, cap.n_samples // 2)))
    far = [FAR_BIN] if cap.n_chirps > 1 and FAR_BIN < cap.n_samples // 2 else []
    all_bins = sorted(set(prof_bins) | set(an_bins) | set(far))
    col = {b: k for k, b in enumerate(all_bins)}

    # Range bins of the segment; with a calibration, RX1 and RX2 are phase-corrected against RX3.
    X = range_bins(cap.radar, i0, i1, all_bins, not opt.no_mean)  # (n, rx, chirps, bins)
    if cal:
        X[:, 0] *= np.complex64(np.exp(-1j * cal["phase_A_rad"]))
        X[:, 1] *= np.complex64(np.exp(-1j * cal["phase_B_rad"]))
    S = np.ascontiguousarray(X.mean(axis=2).transpose(1, 2, 0))  # (rx, bins, n), chirps averaged
    static_db = db(np.mean(np.abs(S.mean(axis=2)) ** 2, axis=0))

    # Which Welch segments the spectra use: (1) none that overlap a moving window (gyro), when enough
    # still data is left; (2) none whose pulse-band power is over ARTIFACT_X x the median (settling of
    # the strap and skin at the start, bumps the gyro misses). The same segments serve every antenna and beam.
    win = int(round(opt.win * fs))
    nwin = n // win
    mot = motion_windows(cap, i0, n, win) if nwin else None
    nseg = min(n, int(round(seg_s * fs)))
    starts = seg_starts(n, nseg)
    keep = None
    moving_w = [k for k, v in enumerate(mot or []) if v is not None and v > MOTION_DPS]
    if moving_w:
        km = np.ones(n, bool)
        for k in moving_w:
            km[k * win : (k + 1) * win if k < nwin - 1 else n] = False
        still_starts = [s for s in starts if km[s : s + nseg].all()]
        if starts_usable(still_starts, n, nseg):
            keep, starts = km, still_starts
            notes.append(f"motion in {len(moving_w)} of {nwin} windows: left out of the spectra")
        else:
            notes.append(
                f"motion in {len(moving_w)} of {nwin} windows and too little still data: the scores "
                "include motion (use --t0/--t1 for a still part)"
            )
    xa = S[:, [col[k] for k in an_bins]].reshape(3 * len(an_bins), n)
    fseg = np.abs(np.fft.fftfreq(nseg, 1.0 / fs))
    pband = (fseg >= PULSE_BAND[0]) & (fseg <= PULSE_BAND[1])
    pw = np.array(
        [np.sum(np.abs(np.fft.fft(detrend(xa[:, s : s + nseg]) * hann(nseg), axis=1)[:, pband]) ** 2) for s in starts]
    )
    good = [s for s, p in zip(starts, pw) if p <= ARTIFACT_X * np.median(pw)]
    n_art = len(starts) - len(good)
    if n_art and starts_usable(good, n, nseg):
        starts = good
        notes.append(
            f"{n_art} spectrum segment(s) left out: pulse-band power over {ARTIFACT_X:g}x the median "
            "(strap/skin settling or a bump)"
        )
    else:
        n_art = 0
    analysed = (
        f"{len(starts)} of {len(seg_starts(n, nseg))} segments of {nseg / fs:.0f} s"
        + (", moving windows left out" if keep is not None else "")
        + (f", {n_art} artifact segment(s) left out" if n_art else "")
    )

    # Range-bin scan: the best bin has the highest cross-validated max-SNR beam.
    scan = []
    for b in an_bins:
        d = bin_scores(S[:, col[b]], fs, bands, seg_s, starts, keep)
        d.update(bin=b, range_cm=100.0 * b * cap.bin_m)
        scan.append(d)
    best = max(scan, key=lambda d: d["beam_cv_db"])
    b = best["bin"]
    xb = S[:, col[b]]
    w = best["_w"]
    best_rx = int(np.argmax(best["snr_rx_db"]))
    single = max((d["snr_rx_db"][r], d["bin"], r) for d in scan for r in range(3))

    # Joint beam over all antennas and analysis bins.
    xj = S[:, [col[k] for k in an_bins]].reshape(3 * len(an_bins), n)
    joint_db = float(db(maxsnr(*band_cov(xj, fs, bands, seg_s, starts=starts))[1]))
    joint_cv = cross_val(*band_cov(xj, fs, bands, seg_s, split=True, starts=starts))

    # Chirp averaging: SNR per chirp vs the average, and the noise split into receiver and frame-level parts.
    chirps = None
    if cap.n_chirps > 1:
        per, beam0 = [], None
        for c in range(cap.n_chirps):
            Spc, Snc = band_cov(X[:, :, c, col[b]].T, fs, bands, seg_s, starts=starts)
            per.append([float(v) for v in db(np.diag(Spc).real / np.diag(Snc).real)])
            if c == 0:
                beam0 = float(db(quad(w, Spc) / quad(w, Snc)))
        chirps = {
            "rx": RX_NAMES[best_rx],
            "per_chirp_db": [p[best_rx] for p in per],
            "avg_db": best["snr_rx_db"][best_rx],
            "gain_db": best["snr_rx_db"][best_rx] - per[0][best_rx],
            "beam_chirp0_db": beam0,
            "beam_gain_db": best["beam_db"] - beam0,
            "expected_db": float(db(cap.n_chirps)),
        }

        def level(x):  # mean PSD in the noise band, dB re 1 LSB^2/Hz
            return float(db(band_cov(x[None, :], fs, bands, seg_s, starts=starts)[1][0, 0].real))

        # receiver noise = the part that differs from chirp to chirp: (chirp 0 - chirp 1) / sqrt 2
        rxn = [level((X[:, r, 0, col[b]] - X[:, r, 1, col[b]]) / np.sqrt(2)) for r in range(3)]
        one = [level(X[:, r, 0, col[b]]) for r in range(3)]
        chirps.update(
            receiver_noise_db=rxn,
            noise_one_chirp_db=one,
            noise_avg_db=[level(S[r, col[b]]) for r in range(3)],
            frame_noise_excess_db=float(np.mean([o - r for o, r in zip(one, rxn)])),
        )
        if far:
            chirps.update(
                far_bin=FAR_BIN,
                far_avg_gain_db=float(
                    np.mean([level(X[:, r, 0, col[FAR_BIN]]) - level(S[r, col[FAR_BIN]]) for r in range(3)])
                ),
            )
        if chirps["frame_noise_excess_db"] > 3.0:
            notes.append(
                f"in bin {b} the noise band is {chirps['frame_noise_excess_db']:.1f} dB above the receiver noise "
                "and shared by the chirps of a frame, so averaging chirps removes little of it"
            )

    # Spatial spectra of both antenna pairs in the best bin (raw snapshots and pulse band).
    theta = np.arange(-90.0, 90.001, 0.25)
    u = np.sin(np.radians(theta))
    doa, doa_plot = {}, {"theta": theta[::4].tolist()}
    for name, o, r in PAIRS:
        x2 = xb[[r, o]]
        sp = doa_spectra(x2 @ x2.conj().T / n, u)
        Spp = best["_Sp"][np.ix_([r, o], [r, o])]
        sp["pulse"] = np.einsum("ig,ij,jg->g", steer2(u).conj(), Spp, steer2(u)).real / 2.0
        doa[name] = {m: float(theta[np.argmax(v)]) for m, v in sp.items()}
        doa_plot[name] = {m: np.maximum(db(v / v.max()), -40.0)[::4].tolist() for m, v in sp.items()}
        doa_plot[name].update(pulse_deg=best["pulse_" + name], static_deg=best["static_" + name])

    # Per-window SNR, angles and motion.
    xp = bandpass(xb, fs, *PULSE_BAND)
    timeline = []
    for k in range(nwin):
        sl = slice(k * win, (k + 1) * win)
        R = xb[:, sl] @ xb[:, sl].conj().T / win
        P = xp[:, sl] @ xp[:, sl].conj().T / win
        Spw, Snw = band_cov(xb[:, sl], fs, bands, opt.win)
        rec = {
            "t_s": (k + 0.5) * win / fs,
            "snr_rx_db": [float(v) for v in db(np.diag(Spw).real / np.diag(Snw).real)],
            "snr_beam_db": float(db(quad(w, Spw) / quad(w, Snw))),
            "motion_dps": mot[k] if mot else None,
        }
        for name, o, r in PAIRS:
            rec["static_" + name] = u_to_deg(pair_u(R, o, r))
            rec["pulse_" + name] = u_to_deg(pair_u(P, o, r))
        timeline.append(rec)
    still = [t for t in timeline if t["motion_dps"] is None or t["motion_dps"] <= MOTION_DPS]
    motion_text = (
        "no IMU data"
        if mot is None
        else f"{len(moving_w)} of {len(timeline)} windows over {MOTION_DPS:g} deg/s gyro RMS"
    )

    def spread(key):
        """Median and IQR of a timeline value over the still windows (all windows if none is still)."""
        v = np.array([t[key] for t in (still or timeline)])
        return {"median": float(np.median(v)), "iqr": float(np.subtract(*np.percentile(v, [75, 25])))}

    # Pulse waveform (no circle fit) and displacement (circle fit) of the max-SNR beam and of RX3.
    y_beam = np.conj(w) @ xb
    disp = {"beam": displacement(y_beam, fs, cap.lam, keep), "RX3": displacement(xb[2], fs, cap.lam, keep)}
    pulse = {"beam": pulse_axis(y_beam, fs, keep), "RX3": pulse_axis(xb[2], fs, keep)}
    if disp["beam"]["arc_deg_per_s"] < 3.0:
        notes.append("the I/Q arc is short (< 3 deg per second): the circle fit and the displacement size are rough")
    if disp["beam"]["centre_spread"] > 0.5:
        notes.append(
            f"the 1-s circle fits disagree (centres spread {disp['beam']['centre_spread']:.1f} x the radius): "
            "the um size from the paper's circle fit is unreliable here; the SNR, the angles and the heart "
            "rate (taken from the waveform without a circle fit) do not depend on it"
        )

    paper_bin = 1 if 1 in col else an_bins[0]
    paper = next(d for d in scan if d["bin"] == paper_bin) if paper_bin in an_bins else None

    def verdict(a, c):
        """Placement verdict for the pair A and B angles against +-ANGLE_OK_DEG ("n/a" without calibration)."""
        if not cal:
            return "n/a (no RX calibration)"
        bad = [nm for nm, v in (("A", a), ("B", c)) if abs(v) > ANGLE_OK_DEG]
        return (
            f"within +-{ANGLE_OK_DEG:g} deg" if not bad else f"outside +-{ANGLE_OK_DEG:g} deg on " + " and ".join(bad)
        )

    if not cal:
        notes.append("no RX calibration: the angles include the RX phase offsets (run the reflector test)")

    # Result (JSON report) and chart data (HTML report).
    res = {
        "capture": cap.label,
        "path": cap.path,
        "made": datetime.datetime.now().isoformat(timespec="seconds"),
        "seconds": dur,
        "fps": fs,
        "chirps": cap.n_chirps,
        "gaps": n_gaps,
        "frames": [i0, i1],
        "calibration": (
            f"{os.path.basename(cal['_path'])} (reflector capture {cal.get('capture', '?')})" if cal else "none"
        ),
        "pulse_band_hz": list(PULSE_BAND),
        "noise_band_hz": list(noise),
        "mean_removal": not opt.no_mean,
        "range_bin_cm": 100.0 * cap.bin_m,
        "wavelength_mm": 1000.0 * cap.lam,
        "scan": [{k: v for k, v in d.items() if not k.startswith("_")} for d in scan],
        "best_bin": b,
        "best_range_cm": best["range_cm"],
        "best_rx": RX_NAMES[best_rx],
        "best_single": {"rx": RX_NAMES[single[2]], "bin": single[1], "snr_db": single[0]},
        "beam_cv_db": best["beam_cv_db"],
        "beam_gain_db": best["beam_cv_db"] - best["snr_rx_db"][best_rx],
        "steered_db": best["steered_db"],
        "steered_u": best["steered_u"],
        "steered_deg": [u_to_deg(v) for v in best["steered_u"]],
        "steered_visible": bool(best["steered_u"][0] ** 2 + best["steered_u"][1] ** 2 <= 1.0),
        "joint": {"bins": an_bins, "beam_db": joint_db, "beam_cv_db": joint_cv},
        "noise_coherence_max": float(
            max(
                abs(best["_Sn"][i, j]) / np.sqrt(best["_Sn"][i, i].real * best["_Sn"][j, j].real)
                for i, j in ((0, 1), (0, 2), (1, 2))
            )
        ),
        "chirps_test": chirps,
        "angles": {
            "paper_bin": paper_bin,
            "paper_static": {"A": paper["static_A"], "B": paper["static_B"]} if paper else None,
            "paper_verdict": verdict(paper["static_A"], paper["static_B"]) if paper else None,
            "pulse": {"A": best["pulse_A"], "B": best["pulse_B"]},
            "pulse_coherence": {"A": best["coh_A"], "B": best["coh_B"]},
            "pulse_verdict": verdict(best["pulse_A"], best["pulse_B"]),
            "spectra_peaks_best_bin": doa,
            "windows_pulse": {"A": spread("pulse_A"), "B": spread("pulse_B")},
            "windows_static": {"A": spread("static_A"), "B": spread("static_B")},
            "windows_used": "still windows" if (still and mot is not None) else "all windows",
        },
        "pulse": {k: {kk: v[kk] for kk in ("hr_bpm", "hr_peak_db", "p2p_lsb", "axis_frac")} for k, v in pulse.items()},
        "displacement": {
            k: {kk: v[kk] for kk in ("p2p_um", "arc_deg_per_s", "radius", "centre_spread")} for k, v in disp.items()
        },
        "motion": motion_text,
        "spectra_from": analysed,
        "timeline": timeline,
        "notes": notes,
    }
    g, das = best["_das"]
    dec = max(1, int(round(fs / 100.0)))
    m10 = min(n, int(10 * fs))
    s0 = 0  # excerpt: 10 s, still if possible, with a typical (median) beam pulse level
    if nwin >= 2:
        med_snr = float(np.median([t["snr_beam_db"] for t in timeline]))

        def excerpt_score(k):  # still first, then a typical (median) pulse level
            mm = max((v or 0.0) for v in (mot[k], mot[k + 1])) if mot else 0.0
            return (mm > MOTION_DPS, abs(0.5 * (timeline[k]["snr_beam_db"] + timeline[k + 1]["snr_beam_db"]) - med_snr))

        s0 = min(range(nwin - 1), key=excerpt_score) * win
    s1 = min(len(pulse["beam"]["wave"]), s0 + m10)
    fsel = (pulse["beam"]["f"] >= 0.5) & (pulse["beam"]["f"] <= 4.0)
    charts = {
        "scan": {
            "bins": an_bins,
            "range_cm": [d["range_cm"] for d in scan],
            "rx": [[d["snr_rx_db"][r] for d in scan] for r in range(3)],
            "beam_cv": [d["beam_cv_db"] for d in scan],
            "steered": [d["steered_db"] for d in scan],
        },
        "profile": {
            "bins": prof_bins,
            "range_cm": [100.0 * k * cap.bin_m for k in prof_bins],
            "static_db": [float(static_db[col[k]]) for k in prof_bins],
        },
        "doa": doa_plot,
        "best_bin": b,
        "das": {"u": g.tolist(), "z": das.tolist(), "best": best["steered_u"]},
        "timeline": {
            "t": [t["t_s"] for t in timeline],
            "pulse_A": [t["pulse_A"] for t in timeline],
            "pulse_B": [t["pulse_B"] for t in timeline],
            "static_A": [t["static_A"] for t in timeline],
            "static_B": [t["static_B"] for t in timeline],
            "snr_rx": [t["snr_rx_db"][best_rx] for t in timeline],
            "snr_beam": [t["snr_beam_db"] for t in timeline],
            "motion": [t["motion_dps"] for t in timeline],
            "best_rx": RX_NAMES[best_rx],
            "best_rx_idx": best_rx,
            "motion_threshold": MOTION_DPS,
        },
        "disp": {
            "t": (np.arange(s0, s1, dec) / fs).tolist(),
            "beam": pulse["beam"]["wave"][s0:s1:dec].tolist(),
            "RX3": pulse["RX3"]["wave"][s0:s1:dec].tolist(),
        },
        "dpsd": {
            "bpm": (60.0 * pulse["beam"]["f"][fsel]).tolist(),
            "beam": db(pulse["beam"]["psd"][fsel]).tolist(),
            "RX3": db(pulse["RX3"]["psd"][fsel]).tolist(),
            "hr": pulse["beam"]["hr_bpm"],
        },
    }
    return res, charts


def print_wrist(r):
    """Print the result of analyze_wrist as a console report."""
    a = r["angles"]
    print(f"\n== {r['capture']}")
    print(
        f"   {r['seconds']:.1f} s at {r['fps']:.1f} frames/s, {r['chirps']} chirp(s)/frame, gaps {r['gaps']}, "
        f"calibration: {r['calibration']}, motion: {r['motion']}; spectra from {r['spectra_from']}"
    )
    print(
        f"   pulse-band SNR = mean PSD {PULSE_BAND[0]:g}-{PULSE_BAND[1]:g} Hz / mean PSD "
        f"{r['noise_band_hz'][0]:g}-{r['noise_band_hz'][1]:g} Hz, dB; angles in deg (placement indicator)"
    )
    print("   bin  range |  RX1   RX2   RX3 | steer  beam  b(cv) | pulseA pulseB cohA cohB | statA statB")
    for d in r["scan"]:
        s = d["snr_rx_db"]
        print(
            f"   {d['bin']:3d} {d['range_cm']:5.1f}cm|{s[0]:5.1f} {s[1]:5.1f} {s[2]:5.1f} |{d['steered_db']:6.1f}"
            f"{d['beam_db']:6.1f}{d['beam_cv_db']:6.1f} |{d['pulse_A']:+6.1f} {d['pulse_B']:+6.1f} "
            f"{d['coh_A']:4.2f} {d['coh_B']:4.2f} |{d['static_A']:+5.1f} {d['static_B']:+5.1f}"
        )
    bs = r["best_single"]
    print(
        f"   best bin {r['best_bin']} ({r['best_range_cm']:.1f} cm): best antenna {r['best_rx']}, max-SNR beam "
        f"{r['beam_cv_db']:.1f} dB cross-validated = {r['beam_gain_db']:+.1f} dB over {r['best_rx']}; "
        f"best single antenna anywhere: {bs['rx']} bin {bs['bin']} {bs['snr_db']:.1f} dB"
    )
    print(
        f"   steered beam {r['steered_db']:.1f} dB at uA {r['steered_u'][0]:+.2f} uB {r['steered_u'][1]:+.2f}"
        + ("" if r["steered_visible"] else "  (outside the visible region: offsets or near field)")
    )
    j = r["joint"]
    print(f"   joint beam over RX1-3 x bins {j['bins'][0]}-{j['bins'][-1]}: {j['beam_cv_db']:.1f} dB cross-validated")
    print(
        f"   noise-band coherence between antennas (bin {r['best_bin']}): at most {r['noise_coherence_max']:.2f}"
        " (near 0 = independent per antenna, so combining antennas averages it down)"
    )
    c = r["chirps_test"]
    if c:
        print(
            f"   chirp averaging ({c['rx']}, bin {r['best_bin']}): {r['chirps']} chirps {c['avg_db']:.1f} dB vs chirp 0 "
            f"{c['per_chirp_db'][0]:.1f} dB -> {c['gain_db']:+.1f} dB (white noise: {c['expected_db']:+.1f}); "
            f"per chirp " + " ".join(f"{v:.1f}" for v in c["per_chirp_db"])
        )
        print(
            f"   noise in bin {r['best_bin']} (dB re 1 LSB^2/Hz, RX1/RX2/RX3): receiver (chirp-to-chirp) "
            + "/".join(f"{v:.1f}" for v in c["receiver_noise_db"])
            + ", one chirp "
            + "/".join(f"{v:.1f}" for v in c["noise_one_chirp_db"])
            + ", averaged "
            + "/".join(f"{v:.1f}" for v in c["noise_avg_db"])
            + f" -> frame-level part {c['frame_noise_excess_db']:+.1f} dB over the receiver noise"
            + (
                f"; empty bin {c['far_bin']}: averaging lowers the noise by {c['far_avg_gain_db']:.1f} dB"
                if "far_bin" in c
                else ""
            )
        )
    if a["paper_static"]:
        print(
            f"   paper's method (raw snapshots, bin {a['paper_bin']}): A {a['paper_static']['A']:+.1f}  "
            f"B {a['paper_static']['B']:+.1f}  -> {a['paper_verdict']}"
        )
    print(
        f"   pulse-band angle (bin {r['best_bin']}): A {a['pulse']['A']:+.1f}  B {a['pulse']['B']:+.1f}  "
        f"(coherence {a['pulse_coherence']['A']:.2f}/{a['pulse_coherence']['B']:.2f}) -> {a['pulse_verdict']}"
    )
    wp = a["windows_pulse"]
    print(
        f"   per {a['windows_used']}: pulse A median {wp['A']['median']:+.1f} (IQR {wp['A']['iqr']:.1f}), "
        f"B median {wp['B']['median']:+.1f} (IQR {wp['B']['iqr']:.1f})"
    )
    for k, d in r["pulse"].items():
        print(
            f"   {k:4s} pulse (no circle fit): HR {d['hr_bpm']:5.1f} bpm (peak {d['hr_peak_db']:+.1f} dB over the band "
            f"median), p2p {d['p2p_lsb']:.2f} LSB, {100 * d['axis_frac']:.0f} % of the band power on one I/Q axis"
        )
    for k, d in r["displacement"].items():
        print(
            f"   {k:4s} displacement (paper's circle fit): p2p {d['p2p_um']:6.1f} um, I/Q arc {d['arc_deg_per_s']:.1f} "
            f"deg/s, fit centres spread {d['centre_spread']:.2f} x the radius (over 0.5: the um size is unreliable)"
        )
    for nt in r["notes"]:
        print("   note: " + nt)


# ----------------------------------------------------------------------------------------------- reflector


def analyze_reflector(cap, opt, cal):
    """Strongest static return in the search bins; RX phase differences there (raw, no calibration).

    The bin is chosen from the coherent (time-averaged) level of the first 2 s; the phases come from the whole
    gap-free segment.

    Args:
        cap: Capture of the reflector.
        opt: Parsed command-line options (t0, t1, refl_bins are used).
        cal: RX calibration from load_cal, or None; with one, the angles after calibration are added.

    Returns:
        Result dict (printed by print_reflector, saved as JSON, and the input of save_cal).
    """
    i0, i1, n_gaps, fs = pick_segment(cap, opt.t0, opt.t1)
    n = i1 - i0
    lo, hi = int(opt.refl_bins[0]), min(int(opt.refl_bins[1]), cap.n_samples // 2 - 2)
    bins = np.arange(0, hi + 2)
    m = min(n, int(round(2 * fs)))
    coh = np.abs(range_bins(cap.radar, i0, i0 + m, bins).mean(axis=(0, 2)))  # (rx, bins)
    prof = db(np.mean(coh**2, axis=0))
    k = lo + int(np.argmax(prof[lo : hi + 1]))
    xk = range_bins(cap.radar, i0, i1, [k])[..., 0].mean(axis=2)  # (n, rx)
    c = xk.mean(axis=0)
    ph = {"A": float(np.angle(c[0] * np.conj(c[2]))), "B": float(np.angle(c[1] * np.conj(c[2])))}
    L = max(1, int(round(fs)))
    blk = xk[: (n // L) * L].reshape(n // L, L, 3).mean(axis=1)
    sd = {nm: float(np.degrees(np.std(wrap(np.angle(blk[:, o] * np.conj(blk[:, r])) - ph[nm])))) for nm, o, r in PAIRS}
    others = [int(v) for v in np.argsort(prof[lo : hi + 1])[::-1][:4] + lo if v != k][:3]
    res = {
        "capture": cap.label,
        "path": cap.path,
        "made": datetime.datetime.now().isoformat(timespec="seconds"),
        "seconds": n / fs,
        "gaps": n_gaps,
        "bin": k,
        "range_m": k * cap.bin_m,
        "peak_over_median_db": float(prof[k] - np.median(prof[lo : hi + 1])),
        "next_bins": [[v, round(v * cap.bin_m, 3), float(prof[v] - prof[k])] for v in others],
        "phase_A_rad": ph["A"],
        "phase_B_rad": ph["B"],
        "phase_A_deg": math.degrees(ph["A"]),
        "phase_B_deg": math.degrees(ph["B"]),
        "phase_spread_deg": sd,
        "gain_vs_rx3": [float(abs(v) / abs(c[2])) for v in c],
        "static_fraction": [float(abs(c[r]) ** 2 / np.mean(np.abs(xk[:, r]) ** 2)) for r in range(3)],
        "search_bins": [lo, hi],
        "notes": [],
    }
    if k in (lo, hi):
        res["notes"].append("the strongest return is at the edge of the search range: check --refl-bins")
    if res["peak_over_median_db"] < 15:
        res["notes"].append("the reflector is less than 15 dB over the other bins: use a bigger plate or less clutter")
    if min(res["static_fraction"]) < 0.9:
        res["notes"].append("the reflector return is not steady (static fraction < 0.9): keep board and plate still")
    if cal:
        res["angle_after_cal_deg"] = {
            nm: u_to_deg(wrap(ph[nm] - cal[f"phase_{nm}_rad"]) / (2 * np.pi * D_LAMBDA)) for nm in ("A", "B")
        }
        res["calibration"] = os.path.basename(cal["_path"])
    return res


def print_reflector(r):
    """Print the result of analyze_reflector as a console report."""
    print(f"\n== reflector {r['capture']}  ({r['seconds']:.1f} s, gaps {r['gaps']})")
    print(
        f"   strongest bin {r['bin']} = {100 * r['range_m']:.1f} cm, {r['peak_over_median_db']:.1f} dB over the median of "
        f"bins {r['search_bins'][0]}-{r['search_bins'][1]}; next: "
        + ", ".join(f"bin {b} ({100 * m:.0f} cm) {d:+.1f} dB" for b, m, d in r["next_bins"])
    )
    print(
        f"   RX phase  A (RX1-RX3) {r['phase_A_deg']:+7.1f} deg (1-s spread {r['phase_spread_deg']['A']:.1f})   "
        f"B (RX2-RX3) {r['phase_B_deg']:+7.1f} deg (1-s spread {r['phase_spread_deg']['B']:.1f})"
    )
    g = r["gain_vs_rx3"]
    print(
        f"   RX gain   RX1/RX3 {g[0]:.2f}  RX2/RX3 {g[1]:.2f};  static fraction "
        + " ".join(f"{v:.3f}" for v in r["static_fraction"])
    )
    if "angle_after_cal_deg" in r:
        aa = r["angle_after_cal_deg"]
        print(f"   with calibration {r['calibration']}: angle A {aa['A']:+.1f} deg, angle B {aa['B']:+.1f} deg")
    for nt in r["notes"]:
        print("   note: " + nt)


def load_cal(path):
    """Load the RX calibration JSON, with its path added as "_path"; None if the file does not exist."""
    if not os.path.exists(path):
        return None
    with open(path) as fh:
        cal = json.load(fh)
    cal["_path"] = path
    return cal


def save_cal(r, path):
    """Save the RX phase offsets (and gains, bin, source) of a reflector result as the calibration file."""
    cal = {
        "phase_A_rad": r["phase_A_rad"],
        "phase_B_rad": r["phase_B_rad"],
        "phase_A_deg": r["phase_A_deg"],
        "phase_B_deg": r["phase_B_deg"],
        "gain_vs_rx3": r["gain_vs_rx3"],
        "bin": r["bin"],
        "range_m": r["range_m"],
        "capture": r["capture"],
        "made": r["made"],
        "note": "RX phase offsets from a reflector at 0 deg (boresight). A = RX1 vs RX3, B = RX2 vs RX3; "
        "the analysis multiplies RX1 by exp(-j phase_A) and RX2 by exp(-j phase_B).",
    }
    with open(path, "w", newline="\n") as fh:
        json.dump(cal, fh, indent=2)
        fh.write("\n")


# ----------------------------------------------------------------------------------------------- reports


def jsonable(v):
    """Convert numpy values in nested dicts/lists/tuples to plain JSON types; non-finite floats become None."""
    if isinstance(v, dict):
        return {str(k): jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [jsonable(x) for x in v]
    if isinstance(v, np.ndarray):
        return jsonable(v.tolist())
    if isinstance(v, (np.integer,)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        return float(v) if math.isfinite(v) else None
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    return v


def write_json(path, obj):
    """Write obj (through jsonable) as indented JSON with a trailing newline."""
    with open(path, "w", newline="\n") as fh:
        json.dump(jsonable(obj), fh, indent=1)
        fh.write("\n")


def f1(v, d=1, signed=False, unit=""):
    """Format a number for the HTML report: d decimals, optional sign, Unicode minus, unit; "–" if missing."""
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    v = round(float(v), d) + 0.0  # no "-0.0"
    s = f"{v:+.{d}f}" if signed and v != 0 else f"{v:.{d}f}"
    return s.replace("-", "−") + unit


def write_reports(res, charts, out, html_report=True, title_prefix=""):
    """Write the JSON report and (unless html_report is False) the HTML report of a wrist analysis.

    Args:
        res, charts: Output of analyze_wrist.
        out: Report folder (created if needed); files are named <capture label>_beamform.json/.html.
        html_report: Also write the HTML report.
        title_prefix: Text put in front of the HTML title.

    Returns:
        List of the written file paths.
    """
    os.makedirs(out, exist_ok=True)
    base = os.path.join(out, res["capture"] + "_beamform")
    write_json(base + ".json", res)
    if not html_report:
        return [base + ".json"]
    e = html.escape
    a, dsp, c = res["angles"], res["displacement"], res["chirps_test"]
    # Summary table: (label, text) rows.
    rows = [
        (
            "Recording",
            f"{res['seconds']:.1f} s, {res['fps']:.1f} frames/s, {res['chirps']} chirp(s) per frame, "
            f"{res['gaps']} gap(s)",
        ),
        ("RX calibration", res["calibration"]),
        ("Motion (gyro)", res["motion"]),
        ("Spectra from", res["spectra_from"]),
        ("Best range bin", f"bin {res['best_bin']} ({res['best_range_cm']:.1f} cm), best antenna {res['best_rx']}"),
        (
            "Max-SNR beam (cross-validated)",
            f"{f1(res['beam_cv_db'])} dB, {f1(res['beam_gain_db'], signed=True)} dB over {res['best_rx']}",
        ),
        (
            "Steered beam (best of the grid)",
            f"{f1(res['steered_db'])} dB at uA {f1(res['steered_u'][0], 2, True)}, "
            f"uB {f1(res['steered_u'][1], 2, True)}"
            + ("" if res["steered_visible"] else " (outside the visible region)"),
        ),
        (
            "Joint beam, RX × bins",
            f"{f1(res['joint']['beam_cv_db'])} dB cross-validated "
            f"(bins {res['joint']['bins'][0]}–{res['joint']['bins'][-1]})",
        ),
    ]
    rows.append(
        (
            "Noise between antennas",
            f"coherence ≤ {f1(res['noise_coherence_max'], 2)} in the noise band "
            "(near 0 = independent, so combining antennas averages it down)",
        )
    )
    if c:
        rows.append(
            (
                "Chirp averaging",
                f"{f1(c['gain_db'], signed=True)} dB on {c['rx']} "
                f"({f1(c['expected_db'], signed=True)} dB expected for white noise)",
            )
        )
        rows.append(
            (
                f"Noise in bin {res['best_bin']}",
                f"{f1(c['frame_noise_excess_db'], signed=True)} dB over the receiver (chirp-to-chirp) noise, shared by "
                f"the chirps of a frame"
                + (
                    f"; in empty bin {c['far_bin']} averaging lowers the noise by {f1(c['far_avg_gain_db'])} dB"
                    if "far_bin" in c
                    else ""
                ),
            )
        )
    if a["paper_static"]:
        rows.append(
            (
                f"Angle, paper's method (bin {a['paper_bin']})",
                f"A {f1(a['paper_static']['A'], 1, True, '°')}, B {f1(a['paper_static']['B'], 1, True, '°')}: "
                f"{a['paper_verdict']}",
            )
        )
    rows.append(
        (
            f"Angle, pulse band (bin {res['best_bin']})",
            f"A {f1(a['pulse']['A'], 1, True, '°')}, B {f1(a['pulse']['B'], 1, True, '°')}: {a['pulse_verdict']}",
        )
    )
    for k, d in res["pulse"].items():
        rows.append(
            (
                f"Pulse, {k} (no circle fit)",
                f"HR {f1(d['hr_bpm'])} bpm (peak {f1(d['hr_peak_db'], 1, True)} dB), "
                f"{f1(d['p2p_lsb'], 2)} LSB p2p, {f1(100 * d['axis_frac'], 0)} % on one I/Q axis",
            )
        )
    for k, d in dsp.items():
        rows.append(
            (
                f"Displacement, {k} (paper's circle fit)",
                f"{f1(d['p2p_um'])} µm p2p, I/Q arc {f1(d['arc_deg_per_s'])}°/s, fit centres spread "
                f"{f1(d['centre_spread'], 2)} × the radius"
                + (" — unreliable" if not d["centre_spread"] or d["centre_spread"] > 0.5 else ""),
            )
        )
    summary = "\n".join(
        f"<tr><th>{e(k)}</th><td>{e(v.replace('+-', '±').replace(' deg', '°'))}</td></tr>" for k, v in rows
    )
    scan_rows = "\n".join(
        "<tr>"
        + "".join(
            f"<td>{e(x)}</td>"
            for x in (
                str(d["bin"]),
                f1(d["range_cm"]),
                *[f1(v) for v in d["snr_rx_db"]],
                f1(d["steered_db"]),
                f1(d["beam_db"]),
                f1(d["beam_cv_db"]),
                f1(d["pulse_A"], 1, True),
                f1(d["pulse_B"], 1, True),
                f1(d["coh_A"], 2),
                f1(d["coh_B"], 2),
                f1(d["static_A"], 1, True),
                f1(d["static_B"], 1, True),
            )
        )
        + "</tr>"
        for d in res["scan"]
    )
    tl_rows = "\n".join(
        "<tr>"
        + "".join(
            f"<td>{e(x)}</td>"
            for x in (
                f1(t["t_s"]),
                f1(t["pulse_A"], 1, True),
                f1(t["pulse_B"], 1, True),
                f1(t["static_A"], 1, True),
                f1(t["static_B"], 1, True),
                *[f1(v) for v in t["snr_rx_db"]],
                f1(t["snr_beam_db"]),
                f1(t["motion_dps"]),
            )
        )
        + "</tr>"
        for t in res["timeline"]
    )
    chirp_tbl = ""
    if c:
        chirp_tbl = (
            "<h3>Chirps</h3><table class='tbl'><tr><th>chirp</th>"
            + "".join(f"<th>{i}</th>" for i in range(len(c["per_chirp_db"])))
            + "<th>average</th></tr>"
            + f"<tr><td>{e(c['rx'])} SNR (dB)</td>"
            + "".join(f"<td>{f1(v)}</td>" for v in c["per_chirp_db"])
            + f"<td>{f1(c['avg_db'])}</td></tr></table>"
        )
    notes = "".join(f"<li>{e(nt)}</li>" for nt in res["notes"]) or "<li>none</li>"
    data = json.dumps(jsonable(charts), allow_nan=False).replace("</", "<\\/")  # "</" escaped inside <script>
    page = (
        REPORT_HTML.replace("__TITLE__", e(title_prefix + "Beamforming test — " + res["capture"]))
        .replace("__SUB__", e(f"{res['made']} · {res['path']}"))
        .replace("__SUMMARY__", summary)
        .replace("__NOTES__", notes)
        .replace("__SCAN__", scan_rows)
        .replace("__TIMELINE__", tl_rows)
        .replace("__CHIRPS__", chirp_tbl)
        .replace("__BIN__", str(res["best_bin"]))
        .replace("__NB__", e(f"{res['noise_band_hz'][0]:g}–{res['noise_band_hz'][1]:g}"))
        .replace("__JS__", REPORT_JS)
        .replace("__DATA__", data)
    )
    with open(base + ".html", "w", encoding="utf-8", newline="\n") as fh:
        fh.write(page)
    return [base + ".json", base + ".html"]


# HTML template of the wrist report; write_reports replaces the __NAME__ placeholders.
REPORT_HTML = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
.viz-root { color-scheme: light; --surface-1:#ffffff; --page:#f9f9f9; --text-primary:#191919; --text-secondary:#666666;
  --grid:#e7e7e7; --base:#c2c2c2; --border:rgba(11,11,11,0.10); --wash:rgba(37,125,224,0.10);
  --s1:#257de0; --s2:#f47230; --s3:#00b894; --s4:#f2a600; }
@media (prefers-color-scheme: dark) { :root:where(:not([data-theme="light"])) .viz-root { color-scheme: dark;
  --surface-1:#191919; --page:#0b0b0b; --text-primary:#efefef; --text-secondary:#9c9c9c; --grid:#303030;
  --base:#474747; --border:rgba(255,255,255,0.10); --wash:rgba(51,140,237,0.16);
  --s1:#338ced; --s2:#e76624; --s3:#00a888; --s4:#d28e05; } }
:root[data-theme="dark"] .viz-root { color-scheme: dark; --surface-1:#191919; --page:#0b0b0b; --text-primary:#efefef;
  --text-secondary:#9c9c9c; --grid:#303030; --base:#474747; --border:rgba(255,255,255,0.10);
  --wash:rgba(51,140,237,0.16); --s1:#338ced; --s2:#e76624; --s3:#00a888; --s4:#d28e05; }
body.viz-root { margin:0; background:var(--page); color:var(--text-primary);
  font-family:system-ui,-apple-system,"Segoe UI",sans-serif; font-size:14px; line-height:1.45; }
main { max-width:1100px; margin:0 auto; padding:20px 16px 48px; }
h1 { font-size:20px; font-weight:600; margin:0 0 2px; } h2 { font-size:16px; font-weight:600; margin:28px 0 8px; }
h3 { font-size:14px; font-weight:600; margin:18px 0 6px; }
.sub, .cap { color:var(--text-secondary); font-size:12px; }
.card { background:var(--surface-1); border:1px solid var(--border); border-radius:8px; padding:12px 14px; margin:10px 0; }
.grid2 { display:grid; grid-template-columns:repeat(auto-fit, minmax(420px, 1fr)); gap:12px; }
table { border-collapse:collapse; font-variant-numeric:tabular-nums; }
.kv th { text-align:left; font-weight:500; color:var(--text-secondary); padding:3px 14px 3px 0; vertical-align:top; }
.kv td { padding:3px 0; }
.tbl { font-size:12px; } .tbl th, .tbl td { padding:3px 8px; border-bottom:1px solid var(--grid); text-align:right; }
.tbl th { color:var(--text-secondary); font-weight:500; }
.legend { display:flex; flex-wrap:wrap; gap:4px 14px; font-size:12px; color:var(--text-secondary); margin:2px 0 4px; }
.lkey { display:inline-block; width:16px; border-top:2px solid; vertical-align:middle; margin-right:6px; }
.lkey.dash { border-top-style:dashed; }
svg { display:block; overflow:visible; }
svg text { fill:var(--text-secondary); font-size:11px; font-family:inherit; }
svg .grid { stroke:var(--grid); stroke-width:1; } svg .base { stroke:var(--base); stroke-width:1; }
svg .ref { stroke:var(--text-secondary); stroke-width:1; opacity:.7; } svg .band { fill:var(--wash); }
svg .ser { fill:none; stroke-width:2; stroke-linejoin:round; stroke-linecap:round; }
svg .dot { stroke:var(--surface-1); stroke-width:2; } svg .cross { stroke:var(--text-secondary); stroke-width:1; }
svg .vis { fill:none; stroke:var(--surface-1); stroke-width:1.5; } svg .hl { fill:none; stroke:var(--text-primary); stroke-width:1.5; }
svg .mark { fill:var(--text-primary); stroke:var(--surface-1); stroke-width:2; }
.tip { position:fixed; display:none; pointer-events:none; z-index:10; background:var(--surface-1); color:var(--text-primary);
  border:1px solid var(--border); border-radius:6px; padding:6px 9px; font-size:12px; box-shadow:0 2px 10px rgba(0,0,0,.18); }
.tip-h { color:var(--text-secondary); margin-bottom:3px; } .tip-r { display:flex; align-items:center; gap:6px; white-space:nowrap; }
.tkey { display:inline-block; width:12px; height:2px; } .tlab { color:var(--text-secondary); }
details summary { cursor:pointer; color:var(--text-secondary); }
ul { margin:4px 0; padding-left:20px; }
</style></head>
<body class="viz-root"><main>
<h1>__TITLE__</h1>
<div class="sub">__SUB__ · device check, not study data</div>
<div class="card"><table class="kv">__SUMMARY__</table></div>
<div class="card"><b>Notes</b><ul>__NOTES__</ul></div>

<h2>Range bins</h2>
<div class="grid2">
 <div class="card"><h3>Pulse-band SNR by range bin</h3><div id="c-scan"></div>
  <div class="cap">Mean PSD in 0.75–5 Hz over mean PSD in __NB__ Hz. Beam = max-SNR combination of RX1–RX3,
  weights fitted on one half of the recording and measured on the other.</div></div>
 <div class="card"><h3>Static level by range bin</h3><div id="c-prof"></div>
  <div class="cap">Time-averaged (coherent) level, mean of RX1–RX3. Includes the board's own TX→RX leakage near bin 0.</div></div>
</div>

<h2>Angles (bin __BIN__)</h2>
<div class="grid2">
 <div class="card"><h3>Spatial spectrum, pair A (RX1–RX3)</h3><div id="c-doa-A"></div></div>
 <div class="card"><h3>Spatial spectrum, pair B (RX2–RX3)</h3><div id="c-doa-B"></div></div>
</div>
<div class="cap">Raw = all slow-time samples (the paper's method; static returns dominate). Pulse band = only what moves
at 0.75–5 Hz. The shaded band is the paper's ±10° placement rule. Without the reflector calibration the angles include the
RX phase offsets. The wrist is in the near field and only millimetres away: its return sits inside bin 0, and with the chip's
real-valued IF the mirror frequency mixes into bin 1 and shifts the pair phase (in the self-test's 3-mm example by up to
about 27°, depending on the target's phase).
Use the angle to compare placements of the same board, not as a geometric angle.</div>
<div class="grid2">
 <div class="card"><h3>Steered-beam pulse SNR over direction (uA, uB)</h3><div id="c-das"></div>
  <div class="cap">uA, uB = sin(angle) along pair A and pair B. The circle is the visible region (uA² + uB² ≤ 1);
  the dot is the best beam.</div></div>
 <div class="card"><h3>Angle per window</h3><div id="c-tl-ang"></div>
  <div class="cap">Solid = pulse band, dashed = raw (paper's method).</div></div>
</div>

<h2>Over time (bin __BIN__)</h2>
<div class="grid2">
 <div class="card"><h3>Pulse-band SNR per window</h3><div id="c-tl-snr"></div></div>
 <div class="card"><h3>Wrist motion per window (gyro RMS)</h3><div id="c-tl-mot"></div></div>
</div>

<h2>Pulse waveform (bin __BIN__)</h2>
<div class="grid2">
 <div class="card"><h3>Pulse waveform, 10-s excerpt</h3><div id="c-disp"></div>
  <div class="cap">A still 10 s with a typical pulse level. Band-pass 0.75–5 Hz, then projected onto the main I/Q axis
  (no circle fit), in ADC units (LSB); the sign is arbitrary. The µm size from the paper's circle fit is in the summary,
  with how much the per-second fits disagree.</div></div>
 <div class="card"><h3>Pulse waveform spectrum</h3><div id="c-dpsd"></div></div>
</div>

<h2>Tables</h2>
<div class="card"><h3>Per range bin</h3>
<table class="tbl"><tr><th>bin</th><th>cm</th><th>RX1 dB</th><th>RX2 dB</th><th>RX3 dB</th><th>steered dB</th><th>beam dB</th>
<th>beam cv dB</th><th>pulse A °</th><th>pulse B °</th><th>coh A</th><th>coh B</th><th>raw A °</th><th>raw B °</th></tr>
__SCAN__</table>
__CHIRPS__
<details><summary>Per window</summary>
<table class="tbl"><tr><th>t s</th><th>pulse A °</th><th>pulse B °</th><th>raw A °</th><th>raw B °</th><th>RX1 dB</th><th>RX2 dB</th>
<th>RX3 dB</th><th>beam dB</th><th>gyro °/s</th></tr>
__TIMELINE__</table></details></div>
</main>
<script type="application/json" id="bf-data">__DATA__</script>
<script>__JS__</script>
</body></html>
"""

# Chart script of the report (inline SVG, no libraries); it reads the chart data from the bf-data JSON element.
REPORT_JS = r"""
(function () {
  'use strict';
  const D = JSON.parse(document.getElementById('bf-data').textContent);
  const NS = 'http://www.w3.org/2000/svg';
  const C = ['var(--s1)', 'var(--s2)', 'var(--s3)', 'var(--s4)'];
  const RAMP = ['#cce3fd', '#b6d5f8', '#9dc8f7', '#84b9f3', '#6aabf1', '#519ced', '#338ced', '#257de0', '#2370cd',
                '#1b64be', '#1757ac', '#0f4a96', '#0e3d7e'];
  const tip = document.createElement('div');
  tip.className = 'tip';
  document.body.appendChild(tip);

  function el(tag, attrs, parent) {
    const e = document.createElementNS(NS, tag);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function txt(parent, x, y, s, anchor) {
    const t = el('text', {x: x, y: y, 'text-anchor': anchor || 'middle'}, parent);
    t.textContent = s;
    return t;
  }
  function ok(v) { return v !== null && v !== undefined && isFinite(v); }
  function fmt(v, d, signed) {
    if (!ok(v)) return '–';
    const s = Math.abs(v).toFixed(d);
    return (v < 0 && +s !== 0 ? '−' : (signed && +s !== 0 ? '+' : '')) + s;
  }
  function ticks(lo, hi, n) {
    const span = hi - lo;
    if (!(span > 0)) return [lo];
    const raw = span / n, mag = Math.pow(10, Math.floor(Math.log10(raw))), e = raw / mag;
    const step = (e >= 7.5 ? 10 : e >= 3.5 ? 5 : e >= 1.5 ? 2 : 1) * mag;
    const out = [];
    for (let k = Math.ceil(lo / step - 1e-9); k * step <= hi + step * 1e-9; k++) out.push(+(k * step).toFixed(10));
    return out;
  }
  function niceRange(lo, hi, n) {
    const t = ticks(lo, hi, n), step = t.length > 1 ? t[1] - t[0] : 1;
    return [Math.floor(lo / step + 1e-9) * step, Math.ceil(hi / step - 1e-9) * step];
  }
  function showTip(ev, head, rows) {
    tip.replaceChildren();
    const h = document.createElement('div');
    h.className = 'tip-h';
    h.textContent = head;
    tip.appendChild(h);
    for (const r of rows) {
      const row = document.createElement('div');
      row.className = 'tip-r';
      if (r.color) {
        const k = document.createElement('span');
        k.className = 'tkey';
        k.style.background = r.color;
        row.appendChild(k);
      }
      const b = document.createElement('b');
      b.textContent = r.value;
      row.appendChild(b);
      const s = document.createElement('span');
      s.className = 'tlab';
      s.textContent = r.label;
      row.appendChild(s);
      tip.appendChild(row);
    }
    tip.style.display = 'block';
    const w = tip.offsetWidth, hh = tip.offsetHeight;
    let x = ev.clientX + 14, y = ev.clientY + 14;
    if (x + w > window.innerWidth - 8) x = ev.clientX - w - 14;
    if (y + hh > window.innerHeight - 8) y = ev.clientY - hh - 14;
    tip.style.left = x + 'px';
    tip.style.top = y + 'px';
  }
  function hideTip() { tip.style.display = 'none'; }
  function legend(host, series) {
    if (series.length < 2) return;
    const lg = document.createElement('div');
    lg.className = 'legend';
    for (const s of series) {
      const it = document.createElement('span');
      const k = document.createElement('span');
      k.className = 'lkey' + (s.dash ? ' dash' : '');
      k.style.borderColor = s.color;
      it.appendChild(k);
      it.appendChild(document.createTextNode(s.name));
      lg.appendChild(it);
    }
    host.appendChild(lg);
  }

  function lineChart(id, spec) {
    const host = document.getElementById(id);
    if (!host || !spec.x.length) return;
    legend(host, spec.series);
    const W = Math.max(340, host.clientWidth || 520), H = spec.height || 220;
    const m = {l: 50, r: 12, t: 18, b: 38};
    const svg = el('svg', {viewBox: '0 0 ' + W + ' ' + H, width: '100%', role: 'img', 'aria-label': spec.aria || ''}, host);
    const xs = spec.x;
    const xlo = spec.xmin !== undefined ? spec.xmin : Math.min.apply(null, xs);
    const xhi = spec.xmax !== undefined ? spec.xmax : Math.max.apply(null, xs);
    const vals = [];
    for (const s of spec.series) for (const v of s.y) if (ok(v)) vals.push(v);
    for (const h of (spec.hlines || [])) vals.push(h.y);
    if (!vals.length) vals.push(0);
    let ylo = spec.ymin !== undefined ? spec.ymin : Math.min.apply(null, vals);
    let yhi = spec.ymax !== undefined ? spec.ymax : Math.max.apply(null, vals);
    if (!(yhi > ylo)) { ylo -= 1; yhi += 1; }
    if (spec.ymin === undefined || spec.ymax === undefined) {
      const r = niceRange(ylo, yhi, 5);
      if (spec.ymin === undefined) ylo = r[0];
      if (spec.ymax === undefined) yhi = r[1];
    }
    const X = v => m.l + (v - xlo) / ((xhi - xlo) || 1) * (W - m.l - m.r);
    const Y = v => H - m.b - (Math.max(ylo, Math.min(yhi, v)) - ylo) / (yhi - ylo) * (H - m.t - m.b);
    const g = el('g', {}, svg);
    for (const b of (spec.bands || [])) {
      el('rect', {x: X(b.x0), y: m.t, width: X(b.x1) - X(b.x0), height: H - m.t - m.b, 'class': 'band'}, g);
      if (b.label) txt(g, (X(b.x0) + X(b.x1)) / 2, m.t - 5, b.label);
    }
    const decs = t => t.length > 1 ? Math.max(0, -Math.floor(Math.log10(t[1] - t[0]) + 1e-9)) : 0;
    const yt = ticks(ylo, yhi, 5), xt = spec.xticks || ticks(xlo, xhi, 6);
    for (const t of yt) {
      el('line', {x1: m.l, x2: W - m.r, y1: Y(t), y2: Y(t), 'class': 'grid'}, g);
      txt(g, m.l - 6, Y(t) + 4, fmt(t, decs(yt)), 'end');
    }
    for (const t of xt) txt(g, X(t), H - m.b + 16, fmt(t, decs(xt)));
    el('line', {x1: m.l, x2: W - m.r, y1: H - m.b, y2: H - m.b, 'class': 'base'}, g);
    txt(g, (m.l + W - m.r) / 2, H - 4, spec.xlabel || '');
    const ym = (m.t + H - m.b) / 2;
    txt(g, 12, ym, spec.ylabel || '').setAttribute('transform', 'rotate(-90 12 ' + ym + ')');
    for (const h of (spec.hlines || [])) {
      el('line', {x1: m.l, x2: W - m.r, y1: Y(h.y), y2: Y(h.y), 'class': 'ref'}, g);
      if (h.label) txt(g, m.l + 4, Y(h.y) - 4, h.label, 'start');
    }
    for (const v of (spec.vlines || [])) {
      if (!ok(v.x)) continue;
      const vx = X(v.x), right = vx > (m.l + W - m.r) / 2;
      el('line', {x1: vx, x2: vx, y1: m.t, y2: H - m.b, 'class': 'ref'}, g);
      if (v.label) txt(g, right ? vx + 4 : vx - 4, m.t + 10 + (v.dy || 0), v.label, right ? 'start' : 'end');
    }
    for (const s of spec.series) {
      let d = '', pen = false;
      xs.forEach((x, i) => {
        const v = s.y[i];
        if (!ok(v)) { pen = false; return; }
        d += (pen ? 'L' : 'M') + X(x).toFixed(1) + ' ' + Y(v).toFixed(1);
        pen = true;
      });
      const p = el('path', {d: d, 'class': 'ser'}, svg);
      p.style.stroke = s.color;
      if (s.dash) p.setAttribute('stroke-dasharray', '6 4');
      if (s.dots) xs.forEach((x, i) => {
        if (!ok(s.y[i])) return;
        el('circle', {cx: X(x), cy: Y(s.y[i]), r: 4, 'class': 'dot'}, svg).style.fill = s.color;
      });
    }
    const cross = el('line', {y1: m.t, y2: H - m.b, 'class': 'cross', visibility: 'hidden'}, svg);
    const hit = el('rect', {x: m.l - 6, y: 0, width: W - m.l - m.r + 12, height: H - m.b + 6, fill: 'transparent'}, svg);
    hit.addEventListener('pointermove', ev => {
      const r = svg.getBoundingClientRect();
      const xv = xlo + ((ev.clientX - r.left) * W / r.width - m.l) / (W - m.l - m.r) * (xhi - xlo);
      let bi = 0, bd = Infinity;
      xs.forEach((x, i) => { const dd = Math.abs(x - xv); if (dd < bd) { bd = dd; bi = i; } });
      cross.setAttribute('x1', X(xs[bi]));
      cross.setAttribute('x2', X(xs[bi]));
      cross.setAttribute('visibility', 'visible');
      showTip(ev, spec.xname ? spec.xname(xs[bi], bi) : String(xs[bi]), spec.series.map(s => ({
        color: s.color, label: s.name,
        value: fmt(s.y[bi], spec.yd === undefined ? 1 : spec.yd, spec.signed) + (spec.yunit || '')})));
    });
    hit.addEventListener('pointerleave', () => { cross.setAttribute('visibility', 'hidden'); hideTip(); });
  }

  function heatmap(id, spec) {
    const host = document.getElementById(id);
    if (!host) return;
    const P = 280, m = {l: 46, r: 64, t: 10, b: 40}, W = m.l + P + m.r, H = m.t + P + m.b;
    const svg = el('svg', {viewBox: '0 0 ' + W + ' ' + H, width: '100%', role: 'img', 'aria-label': spec.aria || ''}, host);
    svg.style.maxWidth = W + 'px';
    const u = spec.u, n = u.length, step = u[1] - u[0], lo = u[0] - step / 2, hi = u[n - 1] + step / 2;
    const X = v => m.l + (v - lo) / (hi - lo) * P, Y = v => m.t + P - (v - lo) / (hi - lo) * P;
    let zlo = Infinity, zhi = -Infinity;
    for (const row of spec.z) for (const v of row) if (ok(v)) { zlo = Math.min(zlo, v); zhi = Math.max(zhi, v); }
    const theme = document.documentElement.getAttribute('data-theme');
    const dark = theme === 'dark' || (theme !== 'light' && window.matchMedia && matchMedia('(prefers-color-scheme: dark)').matches);
    const ramp = dark ? RAMP.slice().reverse() : RAMP;
    const col = v => ramp[Math.max(0, Math.min(ramp.length - 1, Math.round((v - zlo) / ((zhi - zlo) || 1) * (ramp.length - 1))))];
    const cell = P / n;
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++)
      el('rect', {x: X(u[i]) - cell / 2, y: Y(u[j]) - cell / 2, width: cell + 0.4, height: cell + 0.4, fill: col(spec.z[i][j])}, svg);
    el('circle', {cx: X(0), cy: Y(0), r: X(1) - X(0), 'class': 'vis'}, svg);
    for (const t of [-1, -0.5, 0, 0.5, 1]) {
      txt(svg, X(t), m.t + P + 15, fmt(t, 1));
      txt(svg, m.l - 6, Y(t) + 4, fmt(t, 1), 'end');
    }
    txt(svg, m.l + P / 2, H - 4, spec.xlabel);
    txt(svg, 12, m.t + P / 2, spec.ylabel).setAttribute('transform', 'rotate(-90 12 ' + (m.t + P / 2) + ')');
    el('circle', {cx: X(spec.best[0]), cy: Y(spec.best[1]), r: 5, 'class': 'mark'}, svg);
    const gid = 'grad-' + id;
    const lg = el('linearGradient', {id: gid, x1: 0, y1: 1, x2: 0, y2: 0}, el('defs', {}, svg));
    ramp.forEach((c, k) => el('stop', {offset: k / (ramp.length - 1), 'stop-color': c}, lg));
    const lx = m.l + P + 14;
    el('rect', {x: lx, y: m.t, width: 10, height: P, fill: 'url(#' + gid + ')'}, svg);
    txt(svg, lx + 14, m.t + 10, fmt(zhi, 1) + ' dB', 'start');
    txt(svg, lx + 14, m.t + P, fmt(zlo, 1) + ' dB', 'start');
    const hl = el('rect', {width: cell, height: cell, 'class': 'hl', visibility: 'hidden'}, svg);
    const hit = el('rect', {x: m.l, y: m.t, width: P, height: P, fill: 'transparent'}, svg);
    hit.addEventListener('pointermove', ev => {
      const r = svg.getBoundingClientRect();
      const px = (ev.clientX - r.left) * W / r.width, py = (ev.clientY - r.top) * H / r.height;
      const i = Math.max(0, Math.min(n - 1, Math.round((lo + (px - m.l) / P * (hi - lo) - u[0]) / step)));
      const j = Math.max(0, Math.min(n - 1, Math.round((lo + (m.t + P - py) / P * (hi - lo) - u[0]) / step)));
      hl.setAttribute('x', X(u[i]) - cell / 2);
      hl.setAttribute('y', Y(u[j]) - cell / 2);
      hl.setAttribute('visibility', 'visible');
      const deg = v => Math.asin(Math.max(-1, Math.min(1, v))) * 180 / Math.PI;
      showTip(ev, 'uA ' + fmt(u[i], 2, true) + ' · uB ' + fmt(u[j], 2, true), [
        {value: fmt(spec.z[i][j], 1) + ' dB', label: 'pulse-band SNR'},
        {value: fmt(deg(u[i]), 1, true) + '° / ' + fmt(deg(u[j]), 1, true) + '°', label: 'angle A / B'},
        {value: u[i] * u[i] + u[j] * u[j] <= 1 ? 'yes' : 'no', label: 'visible region'}]);
    });
    hit.addEventListener('pointerleave', () => { hl.setAttribute('visibility', 'hidden'); hideTip(); });
  }

  const sc = D.scan;
  lineChart('c-scan', {x: sc.bins, xticks: sc.bins, xlabel: 'range bin', ylabel: 'SNR (dB)', yunit: ' dB',
    xname: (x, i) => 'bin ' + x + ' · ' + fmt(sc.range_cm[i], 1) + ' cm',
    series: [{name: 'RX1', y: sc.rx[0], color: C[0], dots: true}, {name: 'RX2', y: sc.rx[1], color: C[1], dots: true},
             {name: 'RX3', y: sc.rx[2], color: C[2], dots: true},
             {name: 'beam (cross-validated)', y: sc.beam_cv, color: C[3], dots: true}]});
  const pr = D.profile;
  lineChart('c-prof', {x: pr.bins, xlabel: 'range bin', ylabel: 'level (dB re 1 LSB²)', yunit: ' dB',
    xname: (x, i) => 'bin ' + x + ' · ' + fmt(pr.range_cm[i], 1) + ' cm',
    series: [{name: 'static level', y: pr.static_db, color: C[0], dots: true}]});
  for (const p of ['A', 'B']) {
    const d = D.doa[p];
    lineChart('c-doa-' + p, {x: D.doa.theta, xticks: [-90, -60, -30, 0, 30, 60, 90], ymin: -40, ymax: 0,
      xlabel: 'angle (°)', ylabel: 'normalised power (dB)', yunit: ' dB', xname: x => fmt(x, 0, true) + '°',
      bands: [{x0: -10, x1: 10, label: '±10°'}],
      vlines: [{x: d.pulse_deg, label: 'pulse ' + fmt(d.pulse_deg, 1, true) + '°'},
               {x: d.static_deg, label: 'raw ' + fmt(d.static_deg, 1, true) + '°', dy: 14}],
      series: [{name: 'Bartlett, raw', y: d.bartlett, color: C[0]}, {name: 'MVDR, raw', y: d.mvdr, color: C[1]},
               {name: 'ESBM, raw (paper)', y: d.esbm, color: C[2]}, {name: 'Bartlett, pulse band', y: d.pulse, color: C[3]}]});
  }
  heatmap('c-das', {u: D.das.u, z: D.das.z, best: D.das.best, xlabel: 'uA (pair A)', ylabel: 'uB (pair B)'});
  const tl = D.timeline;
  lineChart('c-tl-ang', {x: tl.t, xlabel: 'time (s)', ylabel: 'angle (°)', yunit: '°', signed: true,
    xname: x => fmt(x, 1) + ' s', bands: [], hlines: [{y: 10, label: '+10°'}, {y: -10, label: '−10°'}],
    series: [{name: 'pulse A', y: tl.pulse_A, color: C[0], dots: true}, {name: 'pulse B', y: tl.pulse_B, color: C[1], dots: true},
             {name: 'raw A', y: tl.static_A, color: C[0], dash: true}, {name: 'raw B', y: tl.static_B, color: C[1], dash: true}]});
  lineChart('c-tl-snr', {x: tl.t, xlabel: 'time (s)', ylabel: 'SNR (dB)', yunit: ' dB', xname: x => fmt(x, 1) + ' s',
    series: [{name: tl.best_rx, y: tl.snr_rx, color: C[tl.best_rx_idx], dots: true},
             {name: 'beam', y: tl.snr_beam, color: C[3], dots: true}]});
  if (tl.motion.some(ok)) {
    lineChart('c-tl-mot', {x: tl.t, ymin: 0, xlabel: 'time (s)', ylabel: 'gyro RMS (°/s)', yunit: ' °/s',
      xname: x => fmt(x, 1) + ' s', hlines: [{y: tl.motion_threshold, label: 'motion threshold'}],
      series: [{name: 'gyro RMS', y: tl.motion, color: C[0], dots: true}]});
  } else {
    document.getElementById('c-tl-mot').textContent = 'No IMU data in this capture.';
  }
  lineChart('c-disp', {x: D.disp.t, xlabel: 'time (s)', ylabel: 'signal (LSB)', yunit: ' LSB', yd: 2, signed: true,
    xname: x => fmt(x, 2) + ' s',
    series: [{name: 'beam', y: D.disp.beam, color: C[3]}, {name: 'RX3', y: D.disp.RX3, color: C[2]}]});
  lineChart('c-dpsd', {x: D.dpsd.bpm, xlabel: 'beats per minute', ylabel: 'PSD (dB)', yunit: ' dB', xname: x => fmt(x, 1) + ' bpm',
    vlines: [{x: D.dpsd.hr, label: 'HR ' + fmt(D.dpsd.hr, 1)}],
    series: [{name: 'beam', y: D.dpsd.beam, color: C[3]}, {name: 'RX3', y: D.dpsd.RX3, color: C[2]}]});
})();
"""


# ----------------------------------------------------------------------------------------------- self-test

# Chirp settings of the synthetic captures: start and end frequency (Hz), ADC sample rate (Hz), chirp repetition
# time (s).
SYN = {"f0": 58e9, "f1": 63499298706.0, "fs_adc": 2e6, "chirp_s": 0.000999725}


def synth_radar(secs, targets, ch_phase_deg, ch_gain, noise_lsb, chirps=4, fs_frame=200.0, seed=1):
    """Raw 12-bit frames (frames, 3, chirps, 256) of point targets with a real-valued IF like the chip.

    Args:
        secs: Length, s.
        targets: Dicts with r_m, uA, uB, amp (LSB) and optional disp(t) -> metres.
        ch_phase_deg: Phase offset of each RX, deg.
        ch_gain: Gain of each RX.
        noise_lsb: Standard deviation of the Gaussian noise added to every sample, LSB.
        chirps: Chirps per frame.
        fs_frame: Frame rate, frames/s.
        seed: Random seed of the noise.
    """
    rng = np.random.default_rng(seed)
    N = 256
    lam = C0 / (0.5 * (SYN["f0"] + SYN["f1"]))
    slope = (SYN["f1"] - SYN["f0"]) / (N / SYN["fs_adc"])
    nf = int(round(secs * fs_frame))
    out = np.empty((nf, 3, chirps, N), np.uint16)
    tn = np.arange(N) / SYN["fs_adc"]
    gain = np.asarray(ch_gain, float)[None, :, None, None]
    for a in range(0, nf, 400):
        b = min(nf, a + 400)
        t = (np.arange(a, b) / fs_frame)[:, None] + np.arange(chirps)[None, :] * SYN["chirp_s"]
        sig = rng.normal(0.0, noise_lsb, (b - a, 3, chirps, N))
        for tg in targets:
            r = tg["r_m"] + (tg["disp"](t) if tg.get("disp") else np.zeros_like(t))
            psi = 2 * np.pi * D_LAMBDA * np.array([tg["uA"], tg["uB"], 0.0]) + np.radians(ch_phase_deg)
            arg = (
                ((2 * np.pi * 2 * tg["r_m"] * slope / C0) * tn)[None, None, None, :]
                + (4 * np.pi * r / lam)[:, None, :, None]
                + psi[None, :, None, None]
            )
            sig += tg["amp"] * gain * np.cos(arg)
        out[a:b] = np.clip(np.round(sig + 2048.0), 0, 4095).astype(np.uint16)
    return out


def write_capture(folder, radar, fs_frame, gyro_dps=None):
    """Write a synthetic capture folder in the layout Capture reads.

    Args:
        folder: New capture folder.
        radar: Raw frames from synth_radar.
        fs_frame: Frame rate, frames/s.
        gyro_dps: Optional gyro data (N, 3) in deg/s, written as Bmi270_00/ samples every 5 ms.
    """
    rd = os.path.join(folder, "RadarIfxAvian_00")
    os.makedirs(rd)
    np.save(os.path.join(rd, "radar.npy"), radar)
    cfg = {
        "device_config": {
            "fmcw_single_shape": {
                "start_frequency_Hz": SYN["f0"],
                "end_frequency_Hz": SYN["f1"],
                "sample_rate_Hz": SYN["fs_adc"],
                "num_samples_per_chirp": radar.shape[3],
                "num_chirps_per_frame": radar.shape[2],
                "chirp_repetition_time_s": SYN["chirp_s"],
                "frame_repetition_time_s": 1.0 / fs_frame,
                "rx_antennas": [1, 2, 3],
            }
        }
    }
    with open(os.path.join(rd, "config.json"), "w") as fh:
        json.dump(cfg, fh)
    np.save(
        os.path.join(folder, "radar_timestamps_us.npy"),
        1_000_000 + np.round(np.arange(len(radar)) * 1e6 / fs_frame).astype(np.int64),
    )
    if gyro_dps is not None:
        imd = os.path.join(folder, "Bmi270_00")
        os.makedirs(imd)
        imu = np.zeros((len(gyro_dps), 6), np.int16)
        imu[:, 2] = 8192
        imu[:, 3:6] = np.round(gyro_dps * 65.536).astype(np.int16)
        np.save(os.path.join(imd, "imu.npy"), imu)
        np.save(os.path.join(imd, "imu_timestamps_us.npy"), 1_000_000 + np.arange(len(gyro_dps), dtype=np.int64) * 5000)
        with open(os.path.join(imd, "config.json"), "w") as fh:
            json.dump({"gyr_lsb_per_dps": 65.536}, fh)


def pulse_wave(t, bpm=72.0, p2p_m=50e-6):
    """A pulse-like periodic displacement (three harmonics) with the given peak-to-peak size."""
    f = bpm / 60.0
    shape = lambda tt: (
        np.sin(2 * np.pi * f * tt) + 0.5 * np.sin(4 * np.pi * f * tt + 0.8) + 0.25 * np.sin(6 * np.pi * f * tt + 1.6)
    )
    return p2p_m * shape(t) / np.ptp(shape(np.linspace(0, 1 / f, 2000)))


def selftest(keep=False):
    """Synthetic end-to-end check: builds captures in a temporary folder and runs the analysis on them.

    Args:
        keep: Keep the temporary folder (captures and reports) instead of deleting it.

    Returns:
        Exit code: 0 if every check passed, else 1.
    """
    checks = []

    def check(name, good, detail):
        """Record one check and print PASS/FAIL with its detail."""
        checks.append(bool(good))
        print(f"  {'PASS' if good else 'FAIL'}  {name}: {detail}")

    print("beamform_test self-test (synthetic captures; nothing on the board or in captures/ is touched)")
    opt = build_parser().parse_args([])
    tmp = tempfile.mkdtemp(prefix="bf_selftest_")
    try:
        # Range DFT against numpy's rfft.
        rng = np.random.default_rng(3)
        raw = rng.integers(0, 4096, (50, 3, 2, 256)).astype(np.uint16)
        got = range_bins(raw, 0, 50, [1, 2, 7])
        x = raw.astype(float)
        x -= x.mean(axis=-1, keepdims=True)
        w = hann(256)
        ref = np.fft.rfft(x * w, axis=-1)[..., [1, 2, 7]] * 2.0 / w.sum()
        err = float(np.max(np.abs(got - ref)) / np.max(np.abs(ref)))
        check("range DFT = numpy rfft", err < 1e-4, f"max relative error {err:.1e}")

        # Reflector at 0 deg: find it, measure the RX phase offsets, save and reload them as the calibration.
        bin_m = C0 / (2 * (SYN["f1"] - SYN["f0"]))
        lam = C0 / (0.5 * (SYN["f0"] + SYN["f1"]))
        offs, gains = (40.0, -65.0, 0.0), (1.1, 0.9, 1.0)
        leak = {"r_m": 0.3 * bin_m, "uA": 0.0, "uB": 0.0, "amp": 800.0}
        refl0 = os.path.join(tmp, "refl_0deg")
        write_capture(
            refl0,
            synth_radar(5, [leak, {"r_m": 11 * bin_m, "uA": 0.0, "uB": 0.0, "amp": 300.0}], offs, gains, 8.0, seed=4),
            200.0,
        )
        rr = analyze_reflector(Capture(refl0), opt, None)
        check(
            "reflector found",
            rr["bin"] == 11,
            f"bin {rr['bin']} ({100 * rr['range_m']:.1f} cm), {rr['peak_over_median_db']:.1f} dB over the median",
        )
        check(
            "RX phase offsets",
            abs(rr["phase_A_deg"] - 40) < 1 and abs(rr["phase_B_deg"] + 65) < 1,
            f"A {rr['phase_A_deg']:+.2f} (true +40), B {rr['phase_B_deg']:+.2f} (true -65)",
        )
        cal_path = os.path.join(tmp, "cal.json")
        save_cal(rr, cal_path)
        cal = load_cal(cal_path)

        # Reflector at +30 deg (pair A) / -15 deg (pair B), angles after calibration.
        uA, uB = 0.5, math.sin(math.radians(-15))
        refl1 = os.path.join(tmp, "refl_30deg")
        write_capture(
            refl1,
            synth_radar(5, [leak, {"r_m": 11 * bin_m, "uA": uA, "uB": uB, "amp": 300.0}], offs, gains, 8.0, seed=5),
            200.0,
        )
        r1 = analyze_reflector(Capture(refl1), opt, cal)
        aa = r1["angle_after_cal_deg"]
        check(
            "reflector angle after calibration",
            abs(aa["A"] - 30) < 1 and abs(aa["B"] + 15) < 1,
            f"A {aa['A']:+.2f} (true +30), B {aa['B']:+.2f} (true -15)",
        )

        # Spatial spectra of a single source at +20 deg.
        th = np.arange(-90.0, 90.001, 0.25)
        a0 = steer2(np.array([math.sin(math.radians(20))]))
        sp = doa_spectra(a0 @ a0.conj().T + 0.01 * np.eye(2), np.sin(np.radians(th)))
        pk = {k: float(th[np.argmax(v)]) for k, v in sp.items()}
        check(
            "Bartlett / MVDR / ESBM (Algorithm 2) peaks",
            all(abs(pk[k] - 20) <= 0.5 for k in ("bartlett", "mvdr", "esbm")),
            f"{pk['bartlett']:+.2f} / {pk['mvdr']:+.2f} / {pk['esbm']:+.2f} (true +20)",
        )
        print(
            f"  info  the paper's Eq. 18 as printed peaks at {pk['eq18']:+.1f} deg for the same source at +20 deg "
            f"(its minimum is at {float(th[np.argmin(sp['eq18'])]):+.1f})"
        )

        # Wrist capture: a pulsing target and a strong static return in bin 2, TX leakage, a gyro burst at 20-22 s.
        pA, pB = 0.17, -0.26
        moving = {
            "r_m": 2 * bin_m,
            "uA": pA,
            "uB": pB,
            "amp": 150.0,
            "disp": lambda t: pulse_wave(t) + 150e-6 * np.sin(2 * np.pi * 0.25 * t),
        }
        static = {"r_m": 2 * bin_m, "uA": -0.35, "uB": 0.25, "amp": 600.0}
        secs = 40
        tg = np.arange(secs * 200) / 200.0
        gyro = rng.normal(0, 0.1, (len(tg), 3))
        burst = (tg >= 20) & (tg < 22)
        gyro[burst, 0] += 30 * np.sin(2 * np.pi * 2 * tg[burst])
        wrist = os.path.join(tmp, "wrist")
        write_capture(wrist, synth_radar(secs, [leak, static, moving], offs, gains, 15.0, seed=6), 200.0, gyro)
        res, charts = analyze_wrist(Capture(wrist), opt, cal)
        an = res["angles"]
        check("best bin", res["best_bin"] == 2, f"bin {res['best_bin']} (true 2)")
        tA, tB = u_to_deg(pA), u_to_deg(pB)
        check(
            "pulse angle",
            abs(an["pulse"]["A"] - tA) < 2 and abs(an["pulse"]["B"] - tB) < 2,
            f"A {an['pulse']['A']:+.2f} (true {tA:+.2f}), B {an['pulse']['B']:+.2f} (true {tB:+.2f})",
        )
        best = next(d for d in res["scan"] if d["bin"] == 2)
        sA, sB = u_to_deg(-0.35), u_to_deg(0.25)
        check(
            "raw (paper's) angle follows the strong static return",
            abs(best["static_A"] - sA) < 6 and abs(best["static_B"] - sB) < 6,
            f"A {best['static_A']:+.2f} (static return {sA:+.2f}), B {best['static_B']:+.2f} ({sB:+.2f})",
        )
        g_exp = float(db(sum(v * v for v in gains) / max(gains) ** 2))
        check(
            "max-SNR beam gain",
            abs(res["beam_gain_db"] - g_exp) < 1.0,
            f"{res['beam_gain_db']:+.2f} dB over {res['best_rx']} (maximal-ratio expectation {g_exp:+.2f})",
        )
        check(
            "steered beam points at the pulse",
            abs(res["steered_u"][0] - pA) <= 0.08 and abs(res["steered_u"][1] - pB) <= 0.08,
            f"uA {res['steered_u'][0]:+.2f} uB {res['steered_u'][1]:+.2f} (true {pA:+.2f} {pB:+.2f}, grid 0.05)",
        )
        ct = res["chirps_test"]
        cg = ct["gain_db"]
        check(
            "chirp averaging gain",
            abs(cg - 10 * math.log10(4)) < 1.0,
            f"{cg:+.2f} dB (white noise {10 * math.log10(4):+.2f})",
        )
        check(
            "receiver-noise split",
            abs(ct["frame_noise_excess_db"]) < 1.0 and abs(ct["far_avg_gain_db"] - 6.02) < 1.0,
            f"frame-level part {ct['frame_noise_excess_db']:+.2f} dB (white noise: 0), empty-bin averaging gain "
            f"{ct['far_avg_gain_db']:.2f} dB (6.02)",
        )
        check(
            "noise independent between antennas",
            res["noise_coherence_max"] < 0.15,
            f"max coherence {res['noise_coherence_max']:.3f}",
        )
        hr = res["pulse"]["beam"]["hr_bpm"]
        check("heart rate (waveform, no circle fit)", abs(hr - 72) < 2, f"{hr:.2f} bpm (true 72)")
        cs = res["displacement"]["beam"]["centre_spread"]
        check("circle fits agree on a clean arc", cs < 0.5, f"centres spread {cs:.3f} x the radius")
        true_d = bandpass(pulse_wave(tg) + 150e-6 * np.sin(2 * np.pi * 0.25 * tg), 200.0, *PULSE_BAND) * 1e6
        tp = robust_p2p(true_d, 200.0)
        ep = res["displacement"]["beam"]["p2p_um"]
        check("displacement size", 0.8 < ep / tp < 1.25, f"{ep:.1f} um p2p (true {tp:.1f} um)")
        flagged = [
            k for k, t in enumerate(res["timeline"]) if t["motion_dps"] is not None and t["motion_dps"] > MOTION_DPS
        ]
        check("IMU motion window", flagged == [4], f"flagged windows {flagged} (true [4] = 20-25 s)")
        paths = write_reports(res, charts, os.path.join(tmp, "reports"), title_prefix="SYNTHETIC self-test — ")
        check(
            "reports written",
            all(os.path.getsize(p) > 1000 for p in paths),
            ", ".join(os.path.basename(p) for p in paths),
        )

        # Info only: a target 3 mm away (inside bin 0), pulse angle read in bin 1, for four target phases.
        errs = []
        for k in range(4):
            near = {"r_m": 0.003 + k * lam / 16, "uA": pA, "uB": pB, "amp": 400.0, "disp": lambda t: pulse_wave(t)}
            rad = synth_radar(20, [near], (0, 0, 0), (1, 1, 1), 5.0, chirps=1, seed=10 + k)
            xs = range_bins(rad, 0, len(rad), [1])[:, :, 0, 0].T
            Sp, _ = band_cov(xs, 200.0, (PULSE_BAND, (20.0, 90.0)), 8.0)
            errs.append((u_to_deg(pair_u(Sp, 0, 2)) - u_to_deg(pA), u_to_deg(pair_u(Sp, 1, 2)) - u_to_deg(pB)))
        print(
            "  info  real-valued IF, target 3 mm away (inside bin 0), pulse angle read in bin 1: errors "
            + ", ".join(f"A {a:+.1f}/B {b:+.1f}" for a, b in errs)
            + " deg for four target phases"
            " (the mirror frequency mixes in; read wrist angles as a placement indicator)"
        )
    finally:
        if keep:
            print(f"  kept: {tmp}")
        else:
            shutil.rmtree(tmp, ignore_errors=True)
    n_bad = checks.count(False)
    print(f"self-test: {len(checks) - n_bad} passed, {n_bad} failed")
    return 1 if n_bad else 0


# ----------------------------------------------------------------------------------------------- main


def build_parser():
    """Command-line parser (the self-test also uses it for the default options)."""
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0], epilog="Procedure and how to read the results: docs/beamforming_test.md"
    )
    ap.add_argument("captures", nargs="*", help="capture folders, or folders above them")
    ap.add_argument("--reflector", action="store_true", help="reflector check: strongest far bin, RX phase offsets")
    ap.add_argument(
        "--save-cal",
        action="store_true",
        help="with --reflector: save the offsets as the RX calibration (only for a reflector at 0 deg)",
    )
    ap.add_argument("--cal", default=DEFAULT_CAL, help="calibration file (default host/beamform_cal.json)")
    ap.add_argument("--no-cal", action="store_true", help="ignore the calibration file")
    ap.add_argument("--bins", type=parse_bins, default=parse_bins("1-6"), help="range bins to score (default 1-6)")
    ap.add_argument(
        "--refl-bins",
        type=parse_span,
        default=(9, 100),
        help="reflector search bins (default 9-100, about 25 cm to 2.7 m)",
    )
    ap.add_argument("--t0", type=float, help="start, seconds after the first frame")
    ap.add_argument("--t1", type=float, help="end, seconds after the first frame")
    ap.add_argument("--win", type=float, default=5.0, help="window for the per-window angles, s (default 5)")
    ap.add_argument("--noise-band", help="noise band LO-HI in Hz (default 20-90 at 200 frames/s)")
    ap.add_argument("--no-mean", action="store_true", help="keep each chirp's mean (subtract 2048 only)")
    ap.add_argument("--out", default=DEFAULT_OUT, help="report folder (default captures/beamform)")
    ap.add_argument("--no-html", action="store_true", help="JSON reports only")
    ap.add_argument("--selftest", action="store_true", help="synthetic end-to-end check")
    ap.add_argument("--keep", action="store_true", help="with --selftest: keep the synthetic captures and reports")
    return ap


def main():
    """Command-line entry point: self-test, reflector check or wrist analysis of each capture found."""
    try:
        sys.stdout.reconfigure(errors="replace")
    except AttributeError:
        pass
    ap = build_parser()
    opt = ap.parse_args()
    if opt.selftest:
        sys.exit(selftest(opt.keep))
    if not opt.captures:
        ap.error("give a capture folder (or --selftest)")
    caps = find_captures(opt.captures)
    if opt.save_cal and (not opt.reflector or len(caps) != 1):
        ap.error("--save-cal goes with --reflector and exactly one capture")
    cal = None if opt.no_cal else load_cal(opt.cal)
    print(
        f"calibration: {opt.cal} (reflector capture {cal.get('capture', '?')}, made {cal.get('made', '?')})"
        if cal
        else "calibration: none - angles include the RX phase offsets"
    )
    os.makedirs(opt.out, exist_ok=True)
    for path in caps:
        cap = Capture(path)
        if opt.reflector:
            res = analyze_reflector(cap, opt, cal)
            print_reflector(res)
            write_json(os.path.join(opt.out, cap.label + "_reflector.json"), res)
            if opt.save_cal:
                save_cal(res, opt.cal)
                print(f"   saved the RX calibration to {opt.cal}")
        else:
            res, charts = analyze_wrist(cap, opt, cal)
            print_wrist(res)
            for p in write_reports(res, charts, opt.out, html_report=not opt.no_html):
                print("   report: " + os.path.relpath(p))


if __name__ == "__main__":
    main()
