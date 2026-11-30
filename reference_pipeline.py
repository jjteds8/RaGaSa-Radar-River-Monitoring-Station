#!/usr/bin/env python3
"""
Reference implementation of the RAGASA measurement pipeline (thesis Chapter 3, Eq. 1-5) in Python.
Purpose: golden test values for the ESP32 firmware. Feed the SAME samples to firmware and to this script and compare.
Run: python3 reference_pipeline.py      (prints the self-test)

Pipeline per measurement cycle (paper):
  1. Sample the Doppler IF 4096 points at 8 kHz (512 ms block), DC removed, Hann window, FFT.
  2. Search band 5..1200 Hz. Take the strongest bin, keep bins within 6 dB (power >= peak/3.98) of it,
     the power-weighted centre frequency of those bins is f_c.
  3. v_s = c * f_c / (2 * f0 * sin(theta_i)),  f0 = 24.125 GHz, theta_i = 45 deg  (about 113.7 Hz per m/s)
  4. Read LD2413 distance d (mm -> m). Stage h = H_datum - d  (H_datum = radar reference elevation, set at install).
  5. A(h) = sum_i max(h - z_i, 0) * dy   (bed survey stations z_i, spacing dy)
  6. Q = alpha * beta * v_s * A(h), alpha = 0.80, beta = footprint factor (default 1.0 until calibrated)
  7. Flags: modified z-score M = 0.6745 (x - median)/MAD over recent values, |M| > 3.5 -> outlier;
     v_s < 0.15 m/s -> below detection limit. Flagged values are KEPT and marked (never dropped).
"""
import numpy as np

FS, N = 8000, 4096
F0, C = 24.125e9, 299792458.0
THETA = np.deg2rad(45.0)
BAND = (5.0, 1200.0)
HZ_PER_MS = 2 * F0 * np.sin(THETA) / C          # ~113.7 Hz per m/s
V_MIN = 0.15                                    # m/s detection limit (Fulton et al., 2020)
ALPHA, BETA = 0.80, 1.0
MARGIN_MIN_DB = 10.0                            # PROPOSED (the paper does not fix it): peak vs median band power

def doppler_velocity(x):
    """x: N samples (ADC counts or volts). Returns (v_ms, f_c_hz, peak_margin_db)."""
    x = np.asarray(x, float); assert len(x) == N
    x = x - x.mean()
    X = np.fft.rfft(x * np.hanning(N))           # Hann window; bin width FS/N = 1.953 Hz
    P = np.abs(X) ** 2
    f = np.fft.rfftfreq(N, 1.0 / FS)
    m = (f >= BAND[0]) & (f <= BAND[1])
    fb, Pb = f[m], P[m]
    pk = Pb.max()
    sel = Pb >= pk / 10 ** (6 / 10)              # within 6 dB of the strongest bin
    fc = float((fb[sel] * Pb[sel]).sum() / Pb[sel].sum())
    margin = float(10 * np.log10(pk / np.median(Pb)))
    return fc / HZ_PER_MS, fc, margin

def wetted_area(h, bed_z, dy):
    return float(np.maximum(h - np.asarray(bed_z, float), 0).sum() * dy)

def mad_flags(values, window=None):
    v = np.asarray(values, float)
    if window: v = v[-window:]
    med = np.median(v); mad = np.median(np.abs(v - med))
    if mad == 0: return np.zeros(len(v), float), np.zeros(len(v), bool)
    M = 0.6745 * (v - med) / mad
    return M, np.abs(M) > 3.5

def cycle(x_samples, distance_mm, h_datum, bed_z, dy, alpha=ALPHA, beta=BETA):
    v, fc, margin = doppler_velocity(x_samples)
    d = distance_mm / 1000.0
    h = h_datum - d
    A = wetted_area(h, bed_z, dy)
    Q = alpha * beta * v * A
    flags = []
    if v < V_MIN: flags.append('L')              # below detection limit
    if margin < MARGIN_MIN_DB: flags.append('N') # no clear spectral peak
    return dict(distance_m=d, stage_m=h, velocity_ms=v, centre_hz=fc, margin_db=margin, area_m2=A, discharge_m3s=Q, flags='|'.join(flags) or 'OK')

def synth_block(v_ms, spread_hz=None, noise=0.15, seed=1):
    """Synthetic river echo: many small scatterers around the true Doppler shift (Gaussian spread) + noise."""
    rng = np.random.default_rng(seed)
    t = np.arange(N) / FS
    f0 = v_ms * HZ_PER_MS
    if spread_hz is None: spread_hz = max(4.0, 0.10 * f0)       # scatterer spread grows with velocity
    fs_ = rng.normal(f0, spread_hz, 60)
    x = sum(np.cos(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi)) for f in fs_) / 8.0
    return x + rng.normal(0, noise, N) + 2048.0   # ADC mid-scale offset

if __name__ == '__main__':
    print(f'Hz per m/s at 45 deg: {HZ_PER_MS:.2f}   bin width: {FS/N:.3f} Hz = {FS/N/HZ_PER_MS:.4f} m/s')
    print('--- velocity recovery (true -> measured) ---')
    for v in (0.3, 0.8, 1.5, 3.0, 6.0):
        got, fc, mg = doppler_velocity(synth_block(v, seed=int(v*10)))
        print(f'  {v:4.1f} m/s -> {got:5.2f} m/s   (centre {fc:6.1f} Hz, margin {mg:4.1f} dB, error {abs(got-v)/v*100:4.1f} %)')
        assert abs(got - v) < max(0.035, 0.06 * v), 'velocity recovery out of tolerance'   # about 2 bins (0.017 m/s each) at low speed
    print('--- discharge example (Eq. 2-3) ---')
    bed = [2.0, 1.0, 0.5, 0.8, 1.5]               # surveyed bed elevations z_i (m, site datum), spacing 1 m
    r = cycle(synth_block(1.5, seed=15), distance_mm=1400.0, h_datum=3.0, bed_z=bed, dy=1.0)
    for k, val in r.items(): print(f'  {k:14s} {val if isinstance(val,str) else round(val,3)}')
    assert abs(r['stage_m'] - 1.6) < 1e-9 and abs(r['area_m2'] - 2.6) < 1e-9     # h = 3.0 - 1.4 ; A = 0+0.6+1.1+0.8+0.1
    assert abs(r['discharge_m3s'] - 0.8 * r['velocity_ms'] * 2.6) < 1e-9
    print('--- MAD outlier flag ---')
    series = [0.50, 0.52, 0.49, 0.51, 0.50, 2.40, 0.48]
    M, bad = mad_flags(series)
    print('  series:', series); print('  flagged:', [s for s, b in zip(series, bad) if b])
    assert bad.tolist() == [False, False, False, False, False, True, False]
    print('ALL CHECKS PASSED')
