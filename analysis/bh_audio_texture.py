"""Real texture for the Bahrain sound, cut from CC0 recordings (sources and links in AUDIO_CREDITS.md).

pops.npy   exhaust cracks of a race car lifting off, one per row
air.npy    turbulence and tyre roar of real cars passing a trackside microphone, with the tonal part taken out
road.npy   wind and road noise inside a moving vehicle
No event timing is taken from the recordings: where each sound plays is decided by the drawn cars.
"""
import subprocess
import numpy as np
import scipy.signal as S
from scipy.ndimage import median_filter

SRC = 'build/audio/src/'; SR = 48000


def load(name, a, b):
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-ss', str(a), '-t', str(b - a), '-i', SRC + name, '-ac', '1', '-ar', str(SR), '-f', 'f32le', '-'], capture_output=True, check=True).stdout
    return np.frombuffer(raw, np.float32).astype(float)


def untuned(x):
    """Remove engine notes and hum: keep what spreads across frequency."""
    f, t, Z = S.stft(x, SR, nperseg=2048, noverlap=1536); M = np.abs(Z)
    held, spread = median_filter(M, (1, 13)), median_filter(M, (25, 1))
    x = S.istft(Z * spread ** 2 / (held ** 2 + spread ** 2 + 1e-12), SR, nperseg=2048, noverlap=1536)[1][:len(x)]
    # Notes that slide in pitch slip through that. Hold down only what stands 9.5 dB above its neighbours, so the noise itself is left alone.
    f, t, Z = S.stft(x, SR, nperseg=4096, noverlap=3072); M = np.abs(Z); floor = median_filter(M, (41, 1))
    return S.istft(Z * np.minimum(1, 3 * floor / (M + 1e-12)), SR, nperseg=4096, noverlap=3072)[1][:len(x)]


def level(x, sec):
    n = int(sec * SR); e = np.sqrt(S.oaconvolve(x ** 2, np.hanning(n) / np.hanning(n).sum(), 'same').clip(1e-12)); return x / e


def join(parts, over=.12):
    n = int(over * SR); w = np.sin(np.pi / 2 * np.arange(n) / n); y = parts[0]
    for p in parts[1:]: y = np.r_[y[:-n], y[-n:] * w[::-1] + p[:n] * w, p[n:]]
    return y


def pops():
    x = load('141526.mp3', 32.5, 40.5); h = S.sosfiltfilt(S.butter(2, 900, 'high', fs=SR, output='sos'), x)
    e = S.sosfiltfilt(S.butter(1, 220, 'low', fs=SR, output='sos'), np.abs(h)); slow = S.sosfiltfilt(S.butter(1, 6, 'low', fs=SR, output='sos'), np.abs(h))
    at, _ = S.find_peaks(e / (slow + 1e-6), height=1.7, distance=int(.028 * SR)); out = []
    clean = S.sosfiltfilt(S.butter(2, 180, 'high', fs=SR, output='sos'), x)
    for k in at:
        a = k - int(.0025 * SR); s = clean[a:a + int(.036 * SR)]
        if a < 0 or len(s) < int(.036 * SR): continue
        s = s * np.minimum(1, np.arange(len(s)) / 40) * np.exp(-np.arange(len(s)) / (.010 * SR)); out.append(s / np.abs(s).max())
    return np.array(out, np.float32)


if __name__ == '__main__':
    p = pops(); np.save(SRC + 'pops.npy', p)
    near = [('556039.mp3', 4.2, 9.2), ('556039.mp3', 11.6, 14.2), ('556039.mp3', 30.6, 33.2), ('477658.mp3', 124.0, 131.0), ('477658.mp3', 182.8, 185.6)]
    a = join([level(untuned(load(*q)), .25) for q in near]); a = level(a, .5); np.save(SRC + 'air.npy', a.astype(np.float32))
    r = level(untuned(load('519577.mp3', 20, 44)), .8); np.save(SRC + 'road.npy', r.astype(np.float32))
    print('pops', p.shape, 'air %.1f s, road %.1f s' % (len(a) / SR, len(r) / SR))
    for n, x in (('air', a), ('road', r), ('pops', p.ravel())):
        f, P = S.welch(x, SR, nperseg=4096); print(n, 'dB re 1 kHz:', {h: round(float(10 * np.log10(P[np.argmin(abs(f - h))] / P[np.argmin(abs(f - 1000))])), 1) for h in (60, 125, 250, 500, 1000, 2000, 4000, 8000, 12000)})
