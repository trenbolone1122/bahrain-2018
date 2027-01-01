"""Engine-led sound for the "how it was reconstructed" film, camera-only cut: 1,438 frames at 50 fps, 28.76 s, 48 kHz 16-bit stereo.
Writes making/camera.wav. Same as mix.py without the visor shot; everything before frame 1283 keeps its timing.

Cut from the two finished mixes, data/bahrain_soft.wav (race) and rain/bts3.wav (wet track). The freeze uses car 44's own
separate engine layers. No voices, music, tones or interface sounds.
"""
import os, sys, wave
os.environ['BH_T0'] = '-1.6'; sys.dont_write_bytecode = True
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/'; OUT = ROOT + 'build/audio/mixes/camera.wav'
sys.argv = [sys.argv[0], 'three']; sys.path[:0] = [ROOT + 'analysis', ROOT + 'rain']
import numpy as np
import scipy.signal as S
from scipy.ndimage import median_filter
import bts_audio as B
from bh_audio_mix import filt, rms, db, ramp, smooth, loudness, true_peak, maximum_filter1d

SR, F, N = 48000, 960, 1438 * 960
DRY, WET = ROOT + 'build/audio/mixes/bahrain_soft.wav', ROOT + 'build/audio/mixes/bts3.wav'
mix = np.zeros((N, 2))


def read(path, a, n):
    """n samples from sample a, silent outside the file."""
    with wave.open(path) as w:
        lo, hi = max(a, 0), min(a + n, w.getnframes()); w.setpos(lo); b = np.frombuffer(w.readframes(hi - lo), np.uint8).reshape(-1, 3)
    v = b[:, 0].astype(np.int32) | b[:, 1].astype(np.int32) << 8 | b[:, 2].astype(np.int32) << 16; y = np.zeros((n, 2)); y[lo - a:hi - a] = np.where(v >= 1 << 23, v - (1 << 24), v).reshape(-1, 2) / (1 << 23); return y


def lay(y, at, before, after):
    """Add y, whose first `before` samples lie ahead of film sample `at`, with equal-power joins of twice those lengths."""
    n = len(y); g = np.ones(n)
    if before: g[:2 * before] = np.sin(np.pi / 2 * (np.arange(2 * before) + .5) / (2 * before))
    if after: g[n - 2 * after:] = np.cos(np.pi / 2 * (np.arange(2 * after) + .5) / (2 * after))
    a = at - before; lo, hi = max(a, 0), min(a + n, N); mix[lo:hi] += (y * g[:, None])[lo - a:hi - a]


def cut(path, first, last, at, before=.03, after=.03):
    """Source frames first..last placed at film frame `at`, in sync, with short handles on each side of the cut."""
    p, q = int(before * SR), int(after * SR); lay(read(path, first * F - p, (last - first) * F + p + q), at * F, p, q)


def freeze(at, frames):
    """The race stops: the engine runs down, its layers separate, air is left, then the cockpit is heard coming."""
    tail = int(.12 * SR); n = frames * F + tail; t = np.arange(n) / SR; y = np.zeros((n, 2)); T = .95
    # Run-down: the sound that follows source frame 720, on a playhead that slows to a stop.
    m = int(T * SR); x = np.arange(m) / m; src = read(DRY, 720 * F, m); head = m * (1 - (1 - x) ** 2.4) / 2.4
    fall = np.stack([np.interp(head, np.arange(m), src[:, j]) for j in (0, 1)], 1); dark = filt(fall.T, 'low', 900, 1).T; y[:m] += (fall * (1 - x)[:, None] + dark * x[:, None]) * ((1 - x) ** 1.3)[:, None]
    # Car 44's layers from steady flat-out running, clip 22.0 s on, at 0.7 speed. Steady tones are held close to the noise around them, so the layers whir and rush but do not hum.
    names = B.M.FULL; p = B.M.TMP + 'stems/440.i16'; peak = [float(v) for v in open(p + '.txt')]; k = int((22. - B.M.RIDE0) * SR); q = np.memmap(p, np.int16, 'r').reshape(-1, len(names))[k:k + n]
    def layer(name, lo, hi):
        j = names.index(name); z = q[:, j].astype(np.float64) * peak[j] / 32767; z = filt(np.interp(np.arange(n) * .7, np.arange(n), z), 'band', [lo, hi], 1)
        _, _, X = S.stft(z, SR, nperseg=8192, noverlap=6144); mag = np.abs(X); floor = median_filter(mag.mean(1), 161); X *= np.minimum(1, 1.5 * floor / np.maximum(mag.mean(1), 1e-12))[:, None]
        z = S.istft(X, SR, nperseg=8192, noverlap=6144)[1]; z = np.r_[z, np.zeros(n)][:n]; return z / rms(z)
    orbit = .55 * np.sin(2 * np.pi * t / 5.2)
    def put(z, level, a, b, c, d, pan): th = (1 - pan) * np.pi / 4; g = db(level) * ramp(t, a, b) * (1 - ramp(t, c, d)); y[:, 0] += z * g * np.cos(th); y[:, 1] += z * g * np.sin(th)
    put(layer('block', 90, 2500), -28, .15, .8, 1.3, 2.4, orbit)
    put(layer('intake', 150, 3000), -31, .4, 1.1, 1.8, 3.0, -orbit)
    put(layer('gears', 200, 4500), -34, .7, 1.5, 2.6, 3.7, .7 * orbit)
    put(layer('body', 50, 400), -29, .1, .7, 9, 9.1, 0 * t)
    for j, side in enumerate(('wind_l', 'wind_r')): y[:, j] += layer(side, 180, 7000) * db(-30 + 3 * ramp(t, 2.4, 3.9)) * ramp(t, .1, 1.0)
    lay(y, at * F, 0, tail)


def leave(first, last, at):
    """Join the end of the wet demo to the race: bts3.wav fades out by cos^1.2 over its last 0.12 s, so the race rises by the matching equal-power curve and is full at the picture cut."""
    p = int(.12 * SR); y = read(DRY, first * F - p, (last - first) * F + p); y[:p] *= np.sqrt(1 - np.cos(np.pi / 2 * np.arange(p) / p) ** 2.4)[:, None]; mix[at * F - p:at * F - p + len(y)] += y


cut(DRY, 1170, 1345, 0, before=0)
cut(DRY, 492, 720, 175, after=.004)
freeze(403, 200)
cut(DRY, 1345, 1545, 603, before=.12)                  # the cockpit is heard just before it is seen; the 26.64 s downshift is left out
cut(DRY, 1385, 1545, 803)
cut(WET, 0, 320, 963, before=0, after=0)
leave(720, 875, 1283)

mix[:96] *= np.linspace(0, 1, 96)[:, None]; mix[-480:] *= np.linspace(1, 0, 480)[:, None]     # 2 ms in, 10 ms out: no click, no tail
for _ in range(4):                                      # -16 LUFS with a short, gentle peak limiter
    mix *= db(-16 - loudness(mix)); p = np.abs(mix).max(1); need = np.minimum(1, .97 * db(-1.5) / np.maximum(p, 1e-9)); mix *= smooth(-maximum_filter1d(-need, 289), 48)[:, None]; mix = np.clip(mix, -db(-1.5), db(-1.5))
mix *= min(1, db(-1.2) / true_peak(mix)); assert np.isfinite(mix).all() and mix.shape == (N, 2)
q = np.clip(np.round(mix * 32767 + np.random.default_rng(5).triangular(-1, 0, 1, mix.shape)), -32768, 32767).astype('<i2')
with wave.open(OUT, 'wb') as o: o.setnchannels(2); o.setsampwidth(2); o.setframerate(SR); o.writeframes(q.tobytes())
print(OUT, len(q), 'samples, LUFS %.2f, true peak %.2f dB' % (loudness(q / 32768), 20 * np.log10(true_peak(q / 32768))))
