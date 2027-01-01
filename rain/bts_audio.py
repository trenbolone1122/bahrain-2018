"""Dry-to-wet sound for the 6.4 s water demo: 320 frames at 50 fps, 48 kHz stereo. Writes rain/bts.wav.

Speed ramp and wetness are the picture's own (apex/bh_wet_take.h). Where the picture runs at full speed the sound is the
finished soundtrack itself. Through the slow part the engines are fired again, one ignition at a time, on the slowed
clock, so nothing is time-stretched. Water follows the drawn cars: car 44's own front tyres, and the roost of 31 and 27.
Its onset leans from left to right with the picture's vertical wet line.
"""
import os, subprocess, sys, wave
THREE = "three" in sys.argv                            # third version: bts3.wav, spray held 10 dB under car 44's engine, no film sound, so no floor scrape
TWO = THREE or "two" in sys.argv                            # second version: bts2.wav, less spray, slower opening, gentler return to speed, no ticks
os.environ['BH_T0'] = '-1.6'; os.environ['PYTHONDONTWRITEBYTECODE'] = '1'; sys.dont_write_bytecode = True
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/'; TMP = ROOT + 'build/audio/wet/'; ENGINE = ROOT + 'build/bin/engine'
sys.path.insert(0, ROOT + 'analysis')
import numpy as np
import scipy.signal as S
import bh_audio_mix as M
from bh_audio_mix import filt, rms, db, ramp, smooth, bed, rasp, AIR, ROAD

SR, N = 48000, 320 * 960
SPRAY = 2.91 - 4.5                                     # second version: set from the first version's measured level, less 4.5 dB
PRE, POST = 1.0, .3                                    # seconds rendered around the picture
u = np.arange(-int(PRE * SR), N + int(POST * SR)) / SR; K = len(u); f = u * 50
PITCH = .36 if TWO else .45                                            # share of the slow-down the engines follow: 38 % speed is 65 % pitch, heavy but not mud


def ease(t): t = np.clip(t, 0, 1); return t * t * (3 - 2 * t)
def integral(x): t = np.clip(x / 42, 0, 1); return np.where(x >= 42, x - 21, 42 * t ** 3 * (1 - .5 * t))
def picture(q): return 1116 + q - .62 * (integral(q - 39) - integral(q - 245))
def rate(q): return 1 - .62 * (ease((q - 39) / 42) - ease((q - 245) / 42))


r, wet = rate(f), ease((f - 55) / 133); L = M.ONBOARD(picture(f) / 50)
late = smooth(r, .5 * SR) if TWO else r                # levels in the second version follow a softened copy of the speed ramp
scene = np.cumsum(r ** .7) / SR                        # gusts and gushes run on this clock, so they slow down with the picture


# ---------------------------------------------------------------- engines on the slowed clock
def engine(car, mode, names):
    t, c, _ = M.control(car); k = slice(0, K, SR // M.CTL); o = np.stack([np.interp(L[k], t, c[:, j]) for j in range(7)], 1)
    o[:, 0] *= r[k] ** PITCH; o[:, 1] *= r[k] ** .5; o[:, 5] = c[np.clip(np.searchsorted(t, L[k]), 0, len(t) - 1), 5]
    p = TMP + f'{car}'; o.astype(np.float32).tofile(p + '.f32'); open(p + '.txt', 'w').close()
    subprocess.run([ENGINE, p + '.f32', p + '.txt', str(-PRE), str(100 * car + 5), ROOT + 'apex/sound/assets', p + '.i16', mode], check=True, stdout=subprocess.DEVNULL)
    m = [float(v) for v in open(p + '.i16.txt')]; d = np.fromfile(p + '.i16', np.int16).reshape(-1, len(m))
    y = {n: np.r_[d[:, i].astype(np.float32) * (m[i] / 32767), np.zeros(K, np.float32)][:K] for i, n in enumerate(names)}
    for q in ('.f32', '.txt', '.i16', '.i16.txt'): os.remove(p + q)
    return y


def beside(car):
    """Distance and direction of another car's rear axle from car 44's cockpit. Positive angle is left."""
    o, h, _ = M.path(44, L); w = M.path(car, L)[0] - o; ahead, left = (w * h).sum(1) - 1.8, w[:, 1] * h[:, 0] - w[:, 0] * h[:, 1]
    return np.sqrt(ahead ** 2 + left ** 2 + .8), np.arctan2(left, ahead)


def place(y, ang, width=.92): th = (1 - width * np.sin(ang)) * np.pi / 4; return np.stack([y * np.cos(th), y * np.sin(th)], 1)


def envelope(x, s=.2): return np.sqrt(np.maximum(smooth((x.astype(np.float64) ** 2).mean(1), s * SR), 1e-12))


def dry():
    """Car 44's onboard chain from bh_audio_mix.onboard at the same settings, without gear changes: there are none here."""
    q = engine(44, 'full', M.FULL); norm = lambda x: x / rms(x); v = np.interp(L, *[M.control(44)[i] if i == 0 else M.control(44)[1][:, 1] for i in (0, 1)]) * r ** .5
    slow = smooth(np.random.default_rng(66).normal(size=K // 480 + 2), 7); gust = np.clip(1 + .28 * np.interp(np.arange(K), np.arange(len(slow)) * 480, slow / rms(slow)), .4, 1.8)
    out = np.zeros((K, 2), np.float32); own = out.copy(); ex = norm(q['exhaust'])
    for j, side in enumerate('lr'):
        e = rasp(q['eng_' + side], 700 + j, .8 * M.HISS); e /= rms(e)
        y = e + .09 * ex + .13 * M.peak(norm(q['intake']), 900, .7, 4) + .10 * norm(q['block']) + .07 * norm(q['turbo']); own[:, j] = y
        y += .20 * bed(AIR, K, 710 + j) * (v / 90) ** 2.2 * gust + .30 * bed(ROAD, K, 720 + j) * (v / 90) ** 1.5 + .10 * norm(q['wind_' + side]) + .16 * norm(q['tyre_' + side]) + .26 * norm(q['body'])
        out[:, j] = y
    mid, wide = .5 * out.sum(1), .5 * (out[:, 0] - out[:, 1]); wide = M.WIDTH * filt(wide, 'high', 300, 1); out = np.stack([mid + wide, mid - wide], 1)
    if THREE:                                          # the film's buffeting on the small microphone: chassis rumble and low air
        lean = filt(bed(ROAD, K, 740), 'low', 90, 2); lean *= .55 * gust * (v / 90) ** 1.5 / rms(lean); out = (np.tanh(.42 * (out + lean[:, None]) + .10) - np.tanh(.10)) / .42
    out += (db(3.5) - 1) * filt(out.T, 'high', 1300, 1).T; own = own.mean(1); own += (db(3.5) - 1) * filt(own, 'high', 1300, 1); total = out.copy()
    for car in (31, 27, 14):
        d, ang = beside(car); y = rasp(engine(car, 'far', ['eng', 'hits'])['eng'], 100 + car, M.HISS); y *= .5 / rms(y)
        y = y * (4.2 / np.maximum(d, 3.2)) ** .95 * (1 + .35 * np.cos(ang)); lo = filt(y, 'low', 2200, 1); out += M.PASS * place(lo + (y - lo) * np.exp(-d / 120), ang)
    end = filt(np.tanh(.36 * out).T / .36, 'high', 45, 1).T
    return (end, envelope(own[:, None]) * rms(np.tanh(.36 * total) / .36) / rms(total)) if THREE else end        # and car 44's engine alone, as a level over time


# ---------------------------------------------------------------- water
def load(name):
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-i', TMP + name, '-f', 'f32le', '-ac', '2', '-ar', str(SR), '-'], capture_output=True, check=True).stdout
    return np.frombuffer(raw, np.float32).reshape(-1, 2)


def level(x, ms=60):                                   # take the recording's own swell out, keep its texture
    e = np.sqrt(np.maximum(smooth((x.astype(np.float64) ** 2).mean(1), ms * SR / 1000), 0)); return x / np.maximum(e, .02 * e.max())[:, None]


PASS_ = level(load('462862.mp3'))[int(1.5 * SR):int(3.9 * SR)]     # tyre hiss of a car passing on a wet road
SPLASH = level(filt(load('563021.mp3').T, 'high', 220, 2).T)[int(.66 * SR):int(2.1 * SR)]    # wheel through a puddle, after the first slap


def wash(seed, src, lo, hi):
    """Unbroken water noise from short, overlapping, differently pitched pieces of a recording. No piece repeats in step."""
    g = np.random.default_rng(seed); y = np.zeros(K + SR, np.float32); at = 0
    while at < K:
        speed = g.uniform(lo, hi); m = int(g.uniform(.22, .48) * SR); k = g.uniform(0, len(src) - m * speed - 2); q = np.interp(k + np.arange(m) * speed, np.arange(len(src)), src[:, g.integers(2)])
        y[at:at + m] += q * np.sin(np.pi * (np.arange(m) + .5) / m) * g.choice([-1, 1]); at += int(m * g.uniform(.24, .36))
    return y[:K] / rms(y[:K])


def spray(seed, lo, hi):                               # fine droplets: dense noise whose loudness is itself ragged
    g = np.random.default_rng(seed); x = g.normal(size=K); e = np.abs(filt(g.normal(size=K), 'low', 700, 1)); y = filt(x * (.45 + .55 * e / rms(e)), 'band', [lo, hi], 1); return y / rms(y)


def gush(seed, deep=.55):
    """Uneven film on the road: slow surges and quick pulses, both on the picture's clock."""
    g = np.random.default_rng(seed); n = int(scene[-1] * 1000) + 60; z = [smooth(g.normal(size=n), w) for w in (70, 16)]; p = scene * 1000
    a, b = (np.interp(p, np.arange(n), q / rms(q)) for q in z); return np.exp(deep * 1.1 * np.tanh((.75 * a + .45 * b) / 1.1))    # capped, so no single surge lands like a hit


def tone(bright, dull, k): return bright * k + dull * (1 - k)


def water():
    out = np.zeros((K, 2), np.float32); fast = ((late - .38) / .62); lift = late ** (.06 if TWO else .22); k = (.60 + .25 * fast) if TWO else .45 + .55 * fast           # slower picture, heavier and quieter water
    # Car 44's own front tyres, one each side.
    for j in (0, 1):
        real = wash(810 + j, PASS_, 1.25, 1.9); jet = .75 * wash(820 + j, SPLASH, .8, 1.3) + .75 * spray(830 + j, 2200, 10500)
        low = filt(wash(840 + j, PASS_, .5, .8), 'band', [140, 700], 1); y = tone(.75 * real + jet, 1.05 * real + .62 * filt(jet, 'low', 5200, 1), k) + .40 * low / rms(low)
        out[:, j] += .62 * y * gush(850 + j) * lift
        out[:, 1 - j] += .14 * filt(y, 'low', 2500, 1) * lift
    # Roost off the cars ahead, heavier the closer they are, from where they are drawn.
    for car, g in ((31, 1.), (27, .62)):
        d, ang = beside(car); near = (7 / np.maximum(d, 5.5)) ** (.2 if TWO else .5); y = .70 * wash(860 + car, SPLASH, .7, 1.15) + .60 * wash(870 + car, PASS_, 1.1, 1.6) + .55 * spray(880 + car, 1500, 9000)
        y = tone(y, filt(y, 'low', 4200, 1), k); air = np.exp(-d / 45); lo = filt(y, 'low', 3000, 1)
        out += (g * .85 * place((lo + (y - lo) * air) * gush(890 + car, .7) * near * lift, ang)).astype(np.float32)
    # Sheets of it whipping past: born ahead, gone past one ear, darker as they go.
    d31, a31 = beside(31); g = np.random.default_rng(77); at = scene[int((PRE + 1.35) * SR)]
    while at < scene[-1]:
        i = int(np.searchsorted(scene, at)); n = int(g.uniform(.20, .36) / r[min(i, K - 1)] ** .75 * SR); side = -1 if g.random() < .5 - .25 * np.sin(a31[min(i, K - 1)]) else 1
        speed = g.uniform(.75, 1.35) * r[min(i, K - 1)] ** .3; src = SPLASH if g.random() < .6 else PASS_; b = np.interp((g.uniform(0, max(1, len(src) - n * speed - 2)) + np.arange(n) * speed) % (len(src) - 1), np.arange(len(src)), src[:, g.integers(2)])
        x = np.arange(n) / n; env = (x / .30) ** 2 * np.exp(2 * (1 - x / .30)) * (1 - x) ** .5; dark = filt(b, 'low', 1800, 1); b = (b * (1 - x) + dark * x * 1.4) * env
        s = place(b, side * np.arcsin(np.clip(.10 + 1.0 * x ** 1.4, 0, .98))); e = min(n, K - i)
        out[i:i + e] += (s[:e] * (g.uniform(.40, .85) * r[i] ** .15 * (.5 if THREE else 1))).astype(np.float32); at += g.uniform(.07, .19)
    # Drops striking the halo and helmet: soft, uneven, close.
    d = beside(31)[0]; hits = g.random(K) < 700 / SR * (9 / np.maximum(d, 6)) * r ** .5; size = np.where(hits, np.minimum(g.exponential(1., K), 1.6), 0) * g.choice([-1, 1], K)
    for j in (0, 1) if not THREE else (): y = filt(size * g.uniform(.2, 1, K), 'band', [900, 4200], 1); out[:, j] += (.07 * y / rms(y)).astype(np.float32)
    # The wet line crosses the picture from left to right: water opens in the left ear a little before the right.
    if TWO:                                            # an even climb in decibels while the line crosses, from nothing
        if THREE: return out
        x = (f - 55) / 133; side = np.stack([1.12 * x, 1.12 * x - .12], 1).clip(0, 1); return steady(out) * db(-18 * (1 - side) ** 1.1) * ease(side / .25)
    one = lambda x: np.sin(np.pi / 2 * np.clip(x, 0, 1)); both = one(wet) ** 1.1; first, last = one(1.25 * wet), one(1.25 * wet - .25)
    return out * np.stack([.6 * both + .4 * first, .6 * both + .4 * last], 1)


def steady(w):                                         # hold the slow swells of the spray to about a quarter of their size
    e = np.sqrt(np.maximum(smooth((w ** 2).mean(1), .16 * SR), 1e-12)); ref = rms(w[int((PRE + 3.8) * SR):int((PRE + 5) * SR)])
    return w * np.clip((ref / e) ** .75, .3, 3)[:, None]


def tick(at, gain, speed):
    """A small mechanical click for the on-screen control, from the gear-lever clack already used in the film."""
    from scipy.io import wavfile
    sr, x = wavfile.read(ROOT + 'apex/sound/assets/clack.wav'); x = x.astype(np.float64); x = x.mean(1) if x.ndim > 1 else x; x /= np.abs(x).max(); k = max(0, int(np.argmax(np.abs(x))) - int(.002 * sr)); x = x[k:k + int(.045 * sr)]
    x = np.interp(np.arange(0, len(x) - 1, speed * sr / SR), np.arange(len(x)), x); x = filt(x * np.exp(-np.arange(len(x)) / (.012 * SR)), 'band', [900, 7000], 1); y = np.zeros(K); i = int((PRE + at) * SR); y[i:i + len(x)] = gain * x / np.abs(x).max(); return y[:, None]


def film(at0, n):                                      # the finished soundtrack, clip seconds
    with wave.open(ROOT + 'build/audio/mixes/bahrain.wav') as w: w.setpos(int(round(at0 * SR))); b = np.frombuffer(w.readframes(n), np.uint8).reshape(-1, 3)
    v = b[:, 0].astype(np.int32) | b[:, 1].astype(np.int32) << 8 | b[:, 2].astype(np.int32) << 16; return (np.where(v >= 1 << 23, v - (1 << 24), v) / (1 << 23)).reshape(-1, 2)


def third():
    d, car = dry(); a, z = int(PRE * SR), int(PRE * SR) + N; w = water(); e = envelope(w, .12)
    for hz, gain in ((440, 2.5), (1900, -2.)): was = rms(d); d = M.peak(d.T, hz, .8, gain).T; car = car * rms(d) / was       # broad trims to the tone of the film's own straight
    # Spray rides 10 dB under car 44's engine, keeping a tenth of its own swell. While the line crosses it climbs evenly from nothing.
    w = w * (car / e * np.clip(e / rms(w[a + int(3.8 * SR):z]), .3, 3) ** .1)[:, None] * db(-10)
    x = (f - 55) / 133; side = np.stack([1.12 * x, 1.12 * x - .12], 1).clip(0, 1); w = w * db(-18 * (1 - side) ** 1.1) * ease(side / .25)
    k = .1 / rms(d[a:a + SR // 2]); np.save(TMP + 'parts.npy', np.stack([d[a:z] * k, w[a:z] * k, np.repeat(car[a:z, None], 2, 1) * k]).astype(np.float32)); return finish((d + w) * k)


def main():
    a, z = int(PRE * SR), int(PRE * SR) + N; d = dry()
    head = film(1116 / 50, int(.98 * SR)); f1 = 287; tail = film(picture(np.array(float(f1))) / 50 - .10, int((320 - f1) / 50 * SR + .10 * SR) + 1)
    h = np.zeros((K, 2)); h[a:a + len(head)] = head; i = a + int((f1 / 50 - .10) * SR); e = min(len(tail), K - i); h[i:i + e] = tail[:e]
    # Match the new render to the film where both exist, then cross over while the speed is still the same.
    one, two = slice(a, a + int(.78 * SR)), slice(a + int(5.74 * SR), z); g1, g2 = rms(h[one]) / rms(d[one]), rms(h[two]) / rms(d[two]); print('render against film before matching: %.1f dB at the start, %.1f dB at the end' % (-20 * np.log10(g1), -20 * np.log10(g2)))
    d = d * np.interp(u, [.8, 5.7], [g1, g2])[:, None]; own = rms(h[one])
    c = ramp(u, .50, .80) * (1 - (ramp(u, 5.70, 6.12) if TWO else ramp(u, 5.72, 6.0))); base = d * np.sin(np.pi / 2 * c)[:, None] + h * np.cos(np.pi / 2 * c)[:, None]
    # Dry road noise gives way to water, and the engines step back in the slow part so the spray leads.
    base = base * ((db(-.8 * (1 - late) / .62)) if TWO else db(-1.5 * wet) * db(-2.5 * (1 - r) / .62))[:, None]
    w = water(); w *= own / rms(w[a + int(2.4 * SR):z]) * db(3.2); full = slice(a + int(3.8 * SR), a + int(5 * SR)); print('spray at 3.8-5.0 s against the dry opening: %.2f dB' % (20 * np.log10(rms(w[full]) / own)))
    if TWO: w *= own / rms(w[full]) * db(SPRAY)
    np.save(TMP + 'parts.npy', np.stack([base[a:z], w[a:z]]).astype(np.float32))
    y = base + w
    if not TWO and 'noticks' not in sys.argv: y = y + tick(1.10, .16, 1.15) * own / .11 + tick(3.76, .20, .95) * own / .11
    finish(y)


def finish(y):
    a, z = int(PRE * SR), int(PRE * SR) + N
    y = (np.tanh(.9 * y) / .9)[a:z]; y[:240] *= np.linspace(0, 1, 240)[:, None]; n = int(.12 * SR); y[-n:] *= (np.cos(np.pi / 2 * np.arange(n) / n) ** 1.2)[:, None]
    for _ in range(4):
        y = y * db(-16 - M.loudness(y)); p = np.abs(y).max(1); need = np.minimum(1, .97 * db(-1.5) / np.maximum(p, 1e-9)); y = y * smooth(-M.maximum_filter1d(-need, 289), 48)[:, None]; y = np.clip(y, -db(-1.5), db(-1.5))
    t = M.true_peak(y); y = y * min(1, db(-1.2) / t)
    assert np.isfinite(y).all() and len(y) == N
    q = np.clip(np.round(y * 8388607 + np.random.default_rng(3).triangular(-1, 0, 1, y.shape)), -8388608, 8388607).astype('<i4'); out = next((q for q in sys.argv[1:] if q.endswith('.wav')), ROOT + 'build/audio/mixes/' + ('bts3.wav' if THREE else 'bts2.wav' if TWO else 'bts.wav'))
    with wave.open(out, 'wb') as o: o.setnchannels(2); o.setsampwidth(3); o.setframerate(SR); o.writeframes(q.reshape(-1, 1).view(np.uint8).reshape(-1, 4)[:, :3].tobytes())
    print(out, len(y), 'samples, LUFS %.2f, true peak %.2f dB' % (M.loudness(y), 20 * np.log10(M.true_peak(y))))


if __name__ == '__main__':
    third() if THREE else main()
