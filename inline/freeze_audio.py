"""Final film sound with the freeze before the pass. Writes inline/freeze.wav: 1,438 frames at 50 fps, 28.76 s, 48 kHz 16-bit stereo.

0-215    race, source frames 306-521 (data/bahrain_soft.wav)
216-404  source frame 522 held: the race runs down, car 44's own mechanical layers come forward with the zoom, stay for the
         1.50 s hold and recede; the race then spins back up and reaches frame 522 exactly at 405
405-602  race, source frames 522-719
603-end  making/camera.wav, untouched after the join
No music, interface sounds, risers or added impacts.
"""
import os, sys, wave
os.environ['BH_T0'] = '-1.6'; sys.dont_write_bytecode = True
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/'; sys.path.insert(0, ROOT + 'analysis')
import numpy as np
import scipy.signal as S
from scipy.ndimage import median_filter, uniform_filter1d
import bh_audio_mix as M
from bh_audio_mix import filt, rms, db, ramp, smooth

SR, F, TOTAL = 48000, 960, 1438
HOLD, BACK, CUT, INSTANT = 216, 405, 603, 522          # film frames of the freeze, the restart and the cockpit; the held source frame
DOWN, UP = .80, .70                                    # seconds for the race to run down and to spin back up
DRY = ROOT + 'build/audio/mixes/bahrain_soft.wav'


def read(path, a, n):
    with wave.open(path) as o: o.setpos(a); k = o.getsampwidth(); b = np.frombuffer(o.readframes(n), np.uint8).reshape(-1, k)
    v = sum(b[:, j].astype(np.int32) << 8 * j for j in range(k)); return np.where(v >= 1 << 8 * k - 1, v - (1 << 8 * k), v).reshape(-1, 2) / (1 << 8 * k - 1)


def stop(seconds, forward):
    """The race on a playhead that slows to a stop just after the held frame, or starts from rest and is at full speed on it."""
    m = int(seconds * SR); x = np.arange(m) / m; head = m * (1 - (1 - x) ** 2.4) / 2.4; src = read(DRY, INSTANT * F if forward else INSTANT * F - m, m); src = src if forward else src[::-1]
    y = np.stack([np.interp(head, np.arange(m), src[:, j]) for j in (0, 1)], 1); y = y if forward else y[::-1]; x = x if forward else x[::-1]
    dark = filt(y.T, 'low', 900, 1).T; return (y * (1 - x)[:, None] + dark * x[:, None]) * ((1 - x) ** 1.3)[:, None]


def layers(n):
    """Car 44's separate layers at 0.7 speed, as in the earlier freeze. Steady tones are held close to the noise around them, so they whir and rush but do not hum."""
    names = M.FULL; p = M.TMP + 'stems/440.i16'; peak = [float(v) for v in open(p + '.txt')]; k = int((22. - M.RIDE0) * SR); q = np.memmap(p, np.int16, 'r').reshape(-1, len(names))[k:k + n]; t = np.arange(n) / SR; y = np.zeros((n, 2))
    def layer(name, lo, hi):
        j = names.index(name); z = q[:, j].astype(np.float64) * peak[j] / 32767; z = filt(np.interp(np.arange(n) * .7, np.arange(n), z), 'band', [lo, hi], 1)
        _, _, X = S.stft(z, SR, nperseg=8192, noverlap=6144); mag = uniform_filter1d(np.abs(X), 7, axis=1); X *= np.minimum(1, 1.15 * median_filter(mag, (121, 1)) / np.maximum(mag, 1e-12))
        z = S.istft(X, SR, nperseg=8192, noverlap=6144)[1]; z = np.r_[z, np.zeros(n)][:n]; return z / rms(z)
    a, b = (273 - HOLD) / 50, (348 - HOLD) / 50        # the close hold
    def put(z, level, start, end, pan): th = (1 - pan) * np.pi / 4; g = db(level) * ramp(t, start, a) * ramp(t, 0, .1) * (1 - ramp(t, b, end)) * (1 - ramp(t, (BACK - HOLD) / 50 - .25, (BACK - HOLD) / 50)); y[:, 0] += z * g * np.cos(th); y[:, 1] += z * g * np.sin(th)
    put(layer('block', 90, 2500), -28, -.25, (BACK - HOLD) / 50 + .9, 0); put(layer('body', 50, 400), -31, -.10, (BACK - HOLD) / 50, 0)
    put(layer('intake', 150, 3000), -31, .10, b + 1., .25); put(layer('gears', 200, 3000), -33, .40, b + .8, -.25)
    for j, side in enumerate(('wind_l', 'wind_r')): y[:, j] += layer(side, 180, 7000) * db(-33) * ramp(t, .1, .9) * (1 - ramp(t, b + .3, b + 1.2))
    return y


def main():
    old = read(ROOT + 'build/audio/mixes/camera.wav', 0, TOTAL * F); a = read(DRY, 492 * F, 40 * F); g0 = float((old[180 * F:210 * F] * a[5 * F:35 * F]).sum() / (a[5 * F:35 * F] ** 2).sum()); h, n = 1440, int(.18 * SR); cut = CUT * F
    new = np.zeros((cut + h, 2)); new[:HOLD * F] = read(DRY, 306 * F, HOLD * F); new[BACK * F:] = read(DRY, INSTANT * F, (CUT - BACK) * F + h)
    y = stop(DOWN, True); new[HOLD * F:HOLD * F + len(y)] += y; y = stop(UP, False); new[BACK * F - len(y):BACK * F] += y; new *= g0
    y = layers((BACK - HOLD) * F); new[HOLD * F:BACK * F] += y; new[:3360] *= ramp(np.arange(3360) / 3360, 0, 1)[:, None]        # 70 ms in: hides the end of the previous shot
    top = db(-1.6); need = np.minimum(1, .97 * top / np.maximum(np.abs(new).max(1), 1e-9)); new = np.clip(new * smooth(-M.maximum_filter1d(-need, 289), 48)[:, None], -top, top)
    # Cut to the cockpit with a 60 ms join; from 0.18 s later camera.wav runs on sample for sample.
    x = (np.arange(2 * h) + .5) / (2 * h) * np.pi / 2; mix = old.copy(); mix[:cut + h] = new; mix[cut - h:cut + h] *= np.cos(x)[:, None]; rig = read(DRY, 1345 * F - h, h + n) * g0; rig[:2 * h] *= np.sin(x)[:, None]
    z = np.linspace(1, 0, n - int(.15 * SR)); part = np.r_[np.ones(h + n - len(z)), z][:, None]; mix[cut + h:cut + n] = old[cut + h:cut + n] * (1 - part[2 * h:]); mix[cut - h:cut + n] += rig * part
    assert np.isfinite(mix).all() and mix.shape == (TOTAL * F, 2) and rms(mix[280 * F:340 * F]) > .01
    q = np.round(mix * 32768 + np.random.default_rng(5).triangular(-1, 0, 1, mix.shape)); q[cut + n:] = np.round(old[cut + n:] * 32768); q = np.clip(q, -32768, 32767).astype('<i2'); out = ROOT + 'build/audio/mixes/freeze.wav'
    with wave.open(out, 'wb') as o: o.setnchannels(2); o.setsampwidth(2); o.setframerate(SR); o.writeframes(q.tobytes())
    print(out, len(q), 'samples, film gain %.2f dB, LUFS %.2f, true peak %.2f dB' % (20 * np.log10(g0), M.loudness(q / 32768), 20 * np.log10(M.true_peak(q / 32768))))


if __name__ == '__main__': main()
