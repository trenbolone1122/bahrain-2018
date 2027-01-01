"""Spatial mix of the Bahrain sound: trackside shots with moving sources, then the onboard replay.

Reads the car stems of bh_audio_engine and the motion of bh_audio_timeline. Never reads the reference clip.
Real recorded pops, pass turbulence and road noise carry the texture; where and how loud they play, the microphone
positions, scraping and crowd bed are authored. Output: 2046 frames, 48 kHz, 24 bit.
"""
import gc, os, re, resource, sys
import numpy as np
import scipy.signal as S
from scipy.ndimage import maximum_filter1d
from scipy.interpolate import CubicSpline
from bh_audio_timeline import ROOT, TMP, T0, smooth, picture, FS as CTL, JUMP, ONBOARD, RIDE, RIDE0

SR, FRAMES, SPF, C = 48000, 2046, 960, 343.
N = FRAMES * SPF
rng = np.random.default_rng(1844)
FULL = ['eng_l', 'eng_r', 'exhaust', 'intake', 'block', 'turbo', 'ers', 'gears', 'hit_l', 'hit_r', 'wind_l', 'wind_r', 'tyre_l', 'tyre_r', 'body']
CARS = (44, 31, 27, 14, 10, 20)
START = {RIDE: RIDE0}                              # stems start at T0 on the live clock; the onboard ones run on clip time


def db(x): return 10 ** (x / 20)
def rms(x): return float(np.sqrt(np.mean(np.square(x)) + 1e-20))
def sos(kind, f, order=2): return S.butter(order, f, kind, fs=SR, output='sos')
def filt(x, kind, f, order=2): return S.sosfilt(sos(kind, f, order), x)
def ramp(t, a, b): return np.clip((t - a) / (b - a), 0, 1) ** 2 * (3 - 2 * np.clip((t - a) / (b - a), 0, 1))
def peak(x, f, q, g):
    A, w = 10 ** (g / 40), 2 * np.pi * f / SR; a = np.sin(w) / 2 / q; k = np.cos(w)
    return S.lfilter(np.array([1 + a * A, -2 * k, 1 - a * A]) / (1 + a / A), np.array([1 + a / A, -2 * k, 1 - a / A]) / (1 + a / A), x)


def stems(car, names):
    m = [float(v) for v in open(TMP + f'stems/{car}.i16.txt')]
    d = np.fromfile(TMP + f'stems/{car}.i16', np.int16).reshape(-1, len(m))
    return {n: d[:, i].astype(np.float32) * (m[i] / 32767) for i, n in enumerate(names)}


def aside(car): return np.fromfile(TMP + f'aux_{car}.f32', np.float32).reshape(-1, 3)     # road offset (+ is left), sparks, lock-up


def control(car):
    c = np.fromfile(TMP + f'ctl_{car}.f32', np.float32).reshape(-1, 7); t = START.get(car, T0) + np.arange(len(c)) / CTL
    sh = [l.split() for l in open(TMP + f'shift_{car}.txt')]
    return t, c, [(float(a), int(b), int(d)) for a, b, d in sh]


# ---------------------------------------------------------------- real texture (bh_audio_texture.py)
AIR, ROAD, POPS = (np.load(TMP + f'src/{k}.npy') for k in ('air', 'road', 'pops'))


def bed(x, n, seed):
    """An endless stretch of a recording: long passages from random places, cross-faded, so nothing loops."""
    r = np.random.default_rng(seed); y = np.zeros(n + SR, np.float32); over = SR // 5; w = np.sin(np.pi / 2 * np.arange(over) / over).astype(np.float32); at = -over
    while at < n:
        m = int(r.uniform(1.4, 2.8) * SR); k = int(r.integers(0, len(x) - m)); g = x[k:k + m].copy(); g[:over] *= w; g[-over:] *= w[::-1]
        a = max(0, -at); e = min(m, len(y) - at); y[at + a:at + e] += g[a:e]; at += m - over
    y = y[:n]; return y / rms(y)


def rasp(x, seed, amount, flat=.55):
    """The engine plus real recorded broadband noise let through by its own firings, so the top is breath and not tone."""
    x = x / rms(x); mid = S.sosfiltfilt(sos('band', [260, 2400], 1), x); mid /= rms(mid)
    shot = np.maximum(filt(np.maximum(mid, 0) ** 1.4, 'low', 1100, 1), 0); shot /= rms(shot)
    hiss = filt(filt(bed(AIR, len(x), seed), 'high', 1100, 1), 'low', 11000, 1); hiss /= rms(hiss)
    return filt(x + amount * hiss * (flat + (1 - flat) * shot), 'high', 50).astype(np.float32)


HISS = .20


def crackle(car, n, amount=1.):
    """Unburnt fuel lighting in the pipe, played with real exhaust cracks: a flurry after a lift and in each downshift,
    then a rare stray one while the engine is dragged along."""
    t, c, sh = control(car); y = np.zeros(n + 4000); ev = []; r = np.random.default_rng(5200 + car)
    thr = c[:, 2]; lift = np.flatnonzero((thr[1:] < .5) & (thr[:-1] >= .5) & (c[1:, 1] > 42))
    for k in lift: ev += [(t[k] + .02 + x, .8 * np.exp(-x / .25)) for x in np.cumsum(r.uniform(.05, .13, 4))]
    for a, g0, g1 in sh:
        if g1 < g0: ev += [(a + .010 + x, np.exp(-x / .09)) for x in np.r_[0, np.cumsum(r.uniform(.022, .060, 2))]]
        else: ev.append((a + .022, .75))
    drag = (thr < .08) & (c[:, 0] > 7200); stray = np.flatnonzero(drag & (r.random(len(t)) < 1.2 / CTL)); ev += [(t[k], r.uniform(.12, .3)) for k in stray]
    for at, size in ev:
        i = int((at - START.get(car, T0)) * SR); p = POPS[r.integers(len(POPS))]; q = np.interp(np.arange(0, len(p) - 1, r.uniform(.8, 1.35)), np.arange(len(p)), p)
        if i < 0 or i + len(q) >= n: continue
        y[i:i + len(q)] += size * r.uniform(.5, 1.1) * r.choice([-1, 1]) * q
    return amount * filt(y[:n], 'high', 150).astype(np.float32)


def grains(t, level, seed, lo, hi, rate):
    """Noise carried by an irregular envelope: scraping, scrub."""
    r = np.random.default_rng(seed); n = len(t)
    e = np.abs(filt(r.normal(size=n), 'low', rate, 1)); e /= rms(e)
    return filt(r.normal(size=n), 'band', [lo, hi]) * e ** 1.5 * level


# ---------------------------------------------------------------- geometry
_h = open(ROOT + 'apex/bh_track.h').read(); _b = _h[_h.index('ctrl[N] = {'):]; _b = _b[:_b.index('};')]
LINE = np.array([[float(q) for q in m] for m in re.findall(r'\{(-?[\d.]+)f,(-?[\d.]+)f,[\d.]+f,[\d.]+f\}', _b)]); LINE_S = -644 + 4. * np.arange(len(LINE))


def world(s, d, z):
    x, y = np.interp(s, LINE_S, LINE[:, 0]), np.interp(s, LINE_S, LINE[:, 1])
    hx, hy = np.interp(s + 3, LINE_S, LINE[:, 0]) - np.interp(s - 3, LINE_S, LINE[:, 0]), np.interp(s + 3, LINE_S, LINE[:, 1]) - np.interp(s - 3, LINE_S, LINE[:, 1])
    k = np.hypot(hx, hy); hx, hy = hx / k, hy / k
    return np.stack([x - hy * d, y + hx * d, np.full_like(x, z)], 1), np.stack([hx, hy], 1)


_p = TMP + 'state_cars.csv'; _q = np.genfromtxt(_p, delimiter=',', names=True) if os.path.exists(_p) else None; _paths = {}


def path(car, t):
    """Drawn position and heading, as a smooth curve. Straight joins between samples would make the Doppler pitch jump."""
    if car not in _paths:
        r = _q[_q['car'] == car]; _paths[car] = CubicSpline(r['live_s'], np.stack([smooth(r[k], 7) for k in 'xy'], 1), axis=0)
    f = _paths[car]; t = np.clip(t, f.x[0], f.x[-1]); p = f(t); v = f(t, 1); return p, v / np.maximum(np.hypot(v[:, 0], v[:, 1]), .1)[:, None], np.hypot(v[:, 0], v[:, 1])


class Source:
    """A signal on the live clock, upsampled once, read at the moment each arriving sound left the car."""
    def __init__(self, x): self.x = S.resample_poly(np.concatenate([x, np.zeros(16, np.float32)]), 2, 1).astype(np.float32)
    def at(self, t):
        p = np.clip((t - T0) * SR * 2, 1, len(self.x) - 4); i = p.astype(np.int64); f = (p - i).astype(np.float32); x = self.x
        a, b, c, d = x[i - 1], x[i], x[i + 1], x[i + 2]
        return b + .5 * f * (c - a + f * (2 * a - 5 * b + 4 * c - d + f * (3 * (b - c) + d - a)))


def travel(src, pos, head, tg, mic, face, tau, rear, near, lag, power=1., rough=0, air=0):
    """One path from a moving car to a fixed microphone. Returns left, right."""
    v = mic - pos; r = np.sqrt((v ** 2).sum(1)); arrive = tg + r / C - lag
    te = np.interp(tau, arrive, tg); rr = np.interp(te, tg, r)
    cosf = np.interp(te, tg, (v[:, 0] * head[:, 0] + v[:, 1] * head[:, 1]) / np.maximum(np.hypot(v[:, 0], v[:, 1]), .5))
    az = np.arctan2(-v[:, 1], -v[:, 0]) - face(tg); pan = np.interp(te, tg, np.sin(az))         # + is left of the view
    g = (near / np.maximum(rr, near)) ** power * (1 + rear * (-cosf))
    y = src.at(te) * g.astype(np.float32)
    if rough: y = filt(y, 'low', rough, 1)
    lo = filt(y, 'low', 1500, 1); mid = filt(y, 'low', 5200, 1); a = np.exp(-rr / 260); b = np.exp(-rr / 700)      # air takes the top first
    y = lo + (mid - lo) * b + (y - mid) * a
    if air:                                               # moving air between car and microphone: the far sound swells and fades unevenly, the top most
        k = np.arange(0, len(y), 480); r2 = np.random.default_rng(air); z = [smooth(r2.normal(size=len(k) + 40), w)[20:-20] for w in (9, 4)]; far = np.clip(rr / 160, 0, 1)
        q1, q2 = (np.interp(np.arange(len(y)), k, q / rms(q)) for q in z); low = filt(y, 'low', 900, 1); y = low * db(1.6 * far * q1) + (y - low) * db(3.2 * far * q2)
    th = (1 - .90 * pan) * np.pi / 4
    return np.stack([y * np.cos(th), y * np.sin(th)], 1).astype(np.float32)


def look(knots):
    k = np.array(knots); return lambda t: np.radians(np.interp(t, k[:, 0], k[:, 1]))


def lens(knots, first=0, stop=306):
    """View direction from the film's camera, or the hand-read one while the camera file lists that shot as a placeholder."""
    note = re.search(r'// PLACEHOLDER rows[^\n]*', open(ROOT + 'apex/bh_camera_data.h').read())
    solved = not any(int(a) <= first <= int(b) for a, b in re.findall(r'(\d+)-(\d+)', note[0] if note else ''))
    p = TMP + 'state_lens.csv'
    use = solved and os.path.exists(p); print('view from frame', first, 'film camera' if use else 'hand-read')
    if not use: return look(knots)
    q = np.genfromtxt(p, delimiter=',', names=True); a = np.arctan2(q['ty'] - q['ey'], q['tx'] - q['ex']); f = q['frame'] / 50
    def view(t):
        k = (f >= first / 50 - 1e-6) & (f < (stop or 1e9) / 50 - 1e-6); return np.interp(t, f[k], smooth(np.unwrap(a[k]), 1.5))      # glides between frames
    return view


# start, stop (clip s), microphone, view direction in degrees from +X, shot loudness dB, fixed delay removed
SHOTS = [
    (0.00, 6.12, (181., -9.5, 3.2), lens([(0, 178), (4.7, 176), (5.1, 150), (5.45, 95), (5.8, 45), (6.2, 22)]), -10.5, .028),
    (6.12, 9.84, (690., 9.5, 2.4), lens([(0, 180), (30, 180)], 306, 492), -13.0, .060),
    (9.84, 14.40, (717., 9.0, 3.6), lens([(9.8, 180), (12.2, 182), (13.2, 215), (14.5, 238)], 492, 720), -10.5, .050),
    (14.40, 19.20, (659., -79., 2.2), lens([(14, 52), (16.2, 45), (17.1, 5), (17.8, -45), (19.3, -72)], 720, 960), -10.5, .028),
    (19.20, 22.30, (655., -505., 2.4), lens([(19, 88), (23, 88)], 960, 1071), -15.5, .200),
]


OPEN = (.30, .22, .24, .30, .55)                       # share of open-air tail in each shot; the last camera is the farthest from the cars


def trackside(out):
    print('trackside'); wet = np.zeros_like(out)
    colour = {}
    for car in CARS:
        q = stems(car, ['eng', 'hits']); t, c, sh = control(car)
        n = len(q['eng']); tt = T0 + np.arange(n) / SR
        body = rasp(q['eng'], 100 + car, HISS); body *= .5 / rms(body)
        body += .75 * crackle(car, n) + .40 * filt(q['hits'] / np.abs(q['hits']).max(), 'low', 3600, 1)
        v = np.interp(tt, t, c[:, 1])
        air = .17 * filt(bed(AIR, n, 200 + car), 'high', 160, 1) * (v / 88) ** 2.4                # real pass turbulence
        air += .10 * filt(bed(ROAD, n, 300 + car), 'band', [250, 3500], 1) * (v / 80) ** 1.4      # tyres on the road
        air += .30 * grains(tt, scrape(car, tt), car + 6, 1700, 7500, 160)
        scr = filt(bed(AIR, n, 400 + car), 'band', [420, 2400], 1); air += .30 * scr / rms(scr) * scrub(car, tt)
        colour[car] = (Source(body.astype(np.float32)), Source(air.astype(np.float32)), t[::4], c[::4, 6], aside(car)[::4, 0], Source((body + .8 * air).astype(np.float32)))
    # Background cars borrow a main car's engine. Drawn ones follow their own track: the sound is read where the
    # borrowed car was at the same place on the road, so braking and gear changes happen where they should.
    others = picture(); borrow = {28: 31, 55: 20, 9: 27, 18: 14, 8: 10, 2: 31, 11: 10, 35: 20}; extra = []
    if others:
        for car, base in borrow.items():
            if car in others:
                w = others[car]; bt, bs = colour[base][2], np.maximum.accumulate(colour[base][3]); g = colour[44][2]; a0, a1 = w['span']; on = (g >= a0) & (g <= a1)
                extra.append((base, 0., 1., (g[on], w['s'][::4][on], w['d'][::4][on], np.interp(w['s'][::4][on], bs + 1e-4 * np.arange(len(bs)), bt), car)))
    else: extra += [(31, 2.62, 1.004, None), (20, 4.35, .996, None)]
    for k, (a, b, mic, face, level, lag) in enumerate(SHOTS):
        i0, i1 = max(0, int((a - .10) * SR)), min(N, int((b + .30) * SR)); tau = np.arange(i0, i1) / SR
        mix = np.zeros((len(tau), 2), np.float32); mic = np.array(mic)
        skip = JUMP if k else 0.; tau_in = tau + skip; view = lambda t, f=face, j=skip: f(t - j)      # clip time to live clock
        jobs = [(car, 0., 1., None, 1.) for car in CARS] + [e + (.8,) for e in extra]
        for car, delay, rate, own, amp in jobs:
            src, front, tg, s, side, both = colour[car]; tg = tg + delay
            who = own[4] if own else car
            if own:
                tg, s, side, when = own[:4]; xy, _, _ = path(who, tg); span = np.hypot(xy[:, 0] - mic[0], xy[:, 1] - mic[1]); span[(tg < a + skip - .5) | (tg > b + skip)] = 1e9
                if span.min() > 450: continue                                            # too far off to be heard
                src, front, both = (_Warp(q, tg, even(tg, when, int(np.argmin(span)), span < 1e9)) for q in (src, front, both))
            use = (tg > a + skip - 2.5) & (tg < b + skip + .6) & (np.abs(np.gradient(s, tg)) > 1)
            if use.sum() < 10: continue
            tu = tg[use]; xy, head, pace = path(who, tu - delay); pos = np.c_[xy, np.full(len(xy), .55)]; left = np.c_[-head[:, 1], head[:, 0]]; off = smooth(side[use], 40)
            if delay: shifted, shifted2, both = (_Late(q, delay, rate) for q in (src, front, both))
            else: shifted, shifted2 = src, front
            m = travel(shifted, pos, head, tu, mic, view, tau_in, .38, 9., lag, 1.18, air=1000 * k + who) * amp
            m += travel(shifted2, pos, head, tu, mic, view, tau_in, -.10, 9., lag, 1.15) * amp
            under = pos * [1, 1, -1]; m += .62 * travel(shifted, under, head, tu, mic, view, tau_in, .38, 9., lag, 1.18, rough=2400) * amp
            if k == 0:                                                                    # grandstand wall and pit wall give the shout back
                for wall, g in ((19., .40), (-22., .32)):
                    im = pos.copy(); im[:, 1] = 2 * wall - im[:, 1]; m += g * travel(both, im, head, tu, mic, view, tau_in, .2, 9., lag, rough=3800) * amp
            else:                                                                         # barriers along both sides of the road
                for wall, g in ((13., .30), (-14., .30)):
                    im = np.c_[xy + left * (2 * (wall - off))[:, None], np.full(len(xy), .9)]; m += g * travel(both, im, head, tu, mic, view, tau_in, .1, 9., lag, rough=3000) * amp
            gap = np.sqrt(((mic - pos) ** 2).sum(1)); j = int(np.argmin(gap)); after = tau_in - tu[j] - gap[j] / C
            if gap[j] < 25 and 0 < j < len(tu) - 1:                                       # the wake reaches the microphone just behind the car
                gust = ramp(after, .01, .09) * np.exp(-np.maximum(after - .05, 0) / .28) * (7 / max(gap[j], 7)) ** 1.5 * (pace[j] / 80) ** 2
                m += np.stack([.20 * gust * filt(bed(AIR, len(tau_in), 900 + 7 * car + z), 'low', 900, 1) for z in (0, 1)], 1).astype(np.float32) * amp
            mix += m * ramp(tau_in, tu[0], tu[0] + .4)[:, None].astype(np.float32) if tu[0] > a + skip - 2 else m
        fade = np.sin(np.pi / 2 * ramp(tau, a - .06, a + .16)) if k else np.ones(len(tau))
        if k < 4: fade = fade * np.cos(np.pi / 2 * ramp(tau, b - .04, b + .26))
        else: fade = fade * db(4 * ramp(tau, 20.6, 21.6)) * np.cos(np.pi / 2 * ramp(tau, 21.42, 22.40))
        print(' shot', k + 1, 'rms %.1f dB peak %.2f' % (20 * np.log10(rms(mix)), np.abs(mix).max()))
        level -= 20 * np.log10(rms(mix))
        y = mix * (db(level) * fade)[:, None].astype(np.float32); out[i0:i1] += y; wet[i0:i1] += y * OPEN[k]
    out += far_field(wet, 1.); return colour


def even(t, when, at, used):
    """Reading times for a borrowed engine: right where the car is closest, and never more than 12 % off its own pitch
    elsewhere. Following the road position exactly would sweep the pitch wherever two cars take a corner differently."""
    rate = np.gradient(smooth(when, 40), t); w = np.empty(len(t)); w[at] = when[at]; dt = t[1] - t[0]
    for step in (1, -1):
        i = at
        while 0 <= i + step < len(t):
            r = min(1.12, max(.88, rate[i] + step * .8 * (when[i] - w[i]))); w[i + step] = w[i] + step * r * dt; i += step
    return smooth(w, 40) + max(0., T0 + .1 - w[used].min())         # a car that starts farther back than its lender ever was


class _Late:
    def __init__(self, s, d, r): self.s, self.d, self.r = s, d, r
    def at(self, t): return self.s.at((t - self.d) * self.r + (1 - self.r) * 5)


class _Warp:
    def __init__(self, s, t, when): self.s, self.t, self.when = s, t, when
    def at(self, t): return self.s.at(np.interp(t, self.t, self.when))


def far_field(x, level):
    """Open-air scatter from stands and barriers: a short diffuse tail, dull and wide."""
    n = int(1.6 * SR); r = np.random.default_rng(9); d = np.arange(n) / SR; h = r.normal(size=(n, 2))
    near, late = np.exp(-d / .11) * ramp(d, .012, .04), .34 * np.exp(-d / .38) * ramp(d, .09, .22)             # barriers, then stands and buildings, duller
    h = np.stack([filt(h[:, k] * near, 'low', 2600) + 1.5 * filt(h[:, k] * late, 'low', 1300) for k in (0, 1)], 1); h = filt(h.T, 'high', 160).T; h /= np.sqrt((h ** 2).sum(0))
    m = x.mean(1); return (level * np.stack([S.oaconvolve(m, h[:, k])[:len(m)] for k in (0, 1)], 1)).astype(np.float32)


def drawn(car, t, k):
    v = aside(car)[:, k]; return None if v.min() < 0 else np.interp(t, T0 + np.arange(len(v)) / CTL, v)


def scrape(car, t):                                   # floor on the road, where the picture shows sparks (live clock)
    v = drawn(car, t, 1); t = t - JUMP                # fallback windows were read off the later live shots
    if v is not None: return v
    w = {20: [(7.50, 8.62, 1.)], 44: [(9.75, 10.55, .55)], 31: [(7.3, 8.3, .55), (9.75, 10.6, .7)], 27: [(7.3, 8.3, .6), (9.75, 10.5, .6)], 14: [], 10: []}[car]
    return sum((g * ramp(t, a, a + .08) * (1 - ramp(t, b - .2, b)) for a, b, g in w), np.zeros(len(t)))


def scrub(car, t):                                    # smoke at the pink and orange cars into turn 1; load in the corner
    v = drawn(car, t, 2); t = t - JUMP; y = .35 * ramp(t, 12.2, 13.2) * (1 - ramp(t, 15.4, 16.6))
    if v is not None: return y + 1.1 * v
    if car in (31, 14): y = y + 1.1 * ramp(t, 11.55, 11.7) * (1 - ramp(t, 12.1, 12.35))
    return y


# ---------------------------------------------------------------- onboard
WIDTH, PASS = .45, 1.25


def onboard(out, colour):
    print('onboard'); q = stems(RIDE, FULL); t, c, sh = control(44); n = len(q['eng_l'])
    a, b = 21.15, 33.90; i0, i1 = int(a * SR), int(b * SR); clip = np.arange(i0, i1) / SR; L = ONBOARD(clip)
    on = (L > 5.4) & (L < 9.3); braking = (L > 9.8) & (L < 12.8)
    k0 = i0 - int(round(RIDE0 * SR))
    def cut(x): return x[k0:k0 + len(L)]
    def norm(x, part=on): y = cut(x); return y / rms(y[part])
    v = np.interp(L, t, c[:, 1]); thr = np.interp(L, t, c[:, 2]); acc = np.interp(L, t, c[:, 4])
    mix = np.zeros((len(L), 2), np.float32); pops = cut(crackle(RIDE, n)); ex = norm(q['exhaust'])
    # Slow uneven gusts, shared by both sides: the air over the car is not steady.
    slow = smooth(np.random.default_rng(66).normal(size=len(L) // 480 + 2), 7); slow = np.interp(np.arange(len(L)), np.arange(len(slow)) * 480, slow / rms(slow)); gust = np.clip(1 + .28 * slow, .4, 1.8)
    for j, side in enumerate('lr'):
        e = rasp(cut(q['eng_' + side]), 700 + j, .8 * HISS); e /= rms(e[on])
        y = 1.0 * e + .09 * ex + .13 * peak(norm(q['intake']), 900, .7, 4) + .10 * norm(q['block'])
        y += .07 * norm(q['turbo']) + .012 * norm(q['ers'], braking) + .018 * norm(q['gears'])
        y += .55 * pops
        h = q['hit_' + side]; y += 2.4 * cut(filt(h / np.abs(h).max(), 'low', 4200, 1))
        rush = 1 + 1.3 * ramp(clip, 21.25, 21.84) * (1 - ramp(clip, 21.84, 22.6))
        y += .20 * bed(AIR, len(L), 710 + j) * (v / 90) ** 2.2 * gust * rush + .30 * bed(ROAD, len(L), 720 + j) * (v / 90) ** 1.5 * rush
        y += .10 * norm(q['wind_' + side]) * rush + .16 * norm(q['tyre_' + side]) + .26 * norm(q['body'])
        y += .55 * grains(L, scrape(44, L), 71 + j, 1500, 7000, 170)
        scr = filt(bed(AIR, len(L), 730 + j), 'band', [420, 2400], 1); y += .34 * scr / rms(scr) * (scrub(44, L) + .5 * ramp(L, 11.4, 11.8) * (1 - ramp(L, 13.6, 14.6)))
        mix[:, j] = y
    # The microphone is bolted to car 44: its engine sits in the middle, solid below 300 Hz, with only a little width on top.
    mid, wide = .5 * (mix[:, 0] + mix[:, 1]), .5 * (mix[:, 0] - mix[:, 1]); wide = WIDTH * filt(wide, 'high', 300, 1); k = rms(mix[on]) / rms(np.stack([mid + wide, mid - wide], 1)[on])
    mix = (k * np.stack([mid + wide, mid - wide], 1)).astype(np.float32)
    # Buffeting drives the small microphone: slow air pressure leans on it, and the engine roughens on each gust.
    lean = filt(bed(ROAD, len(L), 740), 'low', 90, 2); lean *= .55 * gust * (v / 90) ** 1.5 / rms(lean); mix = (np.tanh(.42 * (mix + lean[:, None]) + .10) - np.tanh(.10)) / .42
    mix = filt(mix.T, 'high', 45, 1).T.astype(np.float32) * db(.8 * slow)[:, None].astype(np.float32); own = rms(mix[on])
    # More bite on top, and off the throttle less boom and more road, metal and air. Set against voice-free seconds of the clip.
    ease = smooth(1 - np.clip(thr * 1.5, 0, 1), .06 * SR)[:, None]; low = filt(mix.T, 'low', 240, 1).T; high = filt(mix.T, 'high', 1300, 1).T
    mix = (mix - (1 - db(-4 * ease)) * low + (db(3.5 + 2.5 * ease) - 1) * high).astype(np.float32); mix *= own / rms(mix[on])
    near = {}; rest = np.zeros_like(mix)
    for car in (14, 31, 27, 20, 10):
        src, front, tg, s, side, _ = colour[car]; o, h, _ = path(44, tg); w = path(car, tg)[0] - o; ds = (w * h).sum(1); dd = w[:, 1] * h[:, 0] - w[:, 0] * h[:, 1]
        r = np.sqrt(ds ** 2 + dd ** 2 + .8); te = np.interp(L, tg + r / C, tg); rr = np.interp(te, tg, r)
        ang = np.interp(te, tg, np.arctan2(dd, ds)); pan = np.sin(ang)                   # + left
        g = (4.2 / np.maximum(rr, 3.2)) ** .95 * (1 + .35 * np.cos(ang))                 # louder behind another car's exhaust
        y = (src.at(te) + 1.3 * front.at(te)) * g; lo = filt(y, 'low', 2200, 1); y = lo + (y - lo) * np.exp(-rr / 120)
        th = (1 - .92 * pan) * np.pi / 4; near[car] = (float(clip[np.argmin(rr)]), float(rr.min()))
        rest += (PASS * np.stack([y * np.cos(th), y * np.sin(th)], 1)).astype(np.float32)
    print(' own %.2f, closest pass (clip s, m): %s' % (own, near))
    share = [10 * np.log10(np.mean(rest[(clip > x) & (clip <= x + .5)] ** 2) / np.mean(mix[(clip > x) & (clip <= x + .5)] ** 2) + 1e-9) for x in np.arange(22, 31, .5)]
    print(' other cars against car 44, dB per half second from 22 s:', np.round(share, 1), 'share of samples driven past the knee %.4f' % np.mean(np.abs(mix) > 2.4))
    mix = np.tanh(.36 * mix) / .36 + np.tanh(.36 * rest) / .36                            # gentle, and apart: a passing car never pushes car 44 down
    # In under the picture's wipe, then a slow last swell.
    enter = np.sin(np.pi / 2 * ramp(clip, 21.20, 22.26)) * db(-2.5 * (1 - ramp(clip, 21.9, 23.1))); leave = db(-11.5 * np.maximum(clip - 31.05, 0) ** 1.25) * (1 - ramp(clip, 33.2, 33.88))
    mix = mix * (db(-9.5) * enter * leave)[:, None].astype(np.float32); out[i0:i1] += mix
    end = np.concatenate([mix[-int(1.6 * SR):], np.zeros((int(1.4 * SR), 2), np.float32)]); at = i1 - int(1.6 * SR)      # the place rings on after the picture goes
    out[at:at + len(end)] += far_field(end, .30)
    # The race goes on behind the end card: the same engines driving away, quieter with distance and never filtered shut.
    del q, rest, near, ex, pops; c0, c1 = 30.6, 36.25; u = np.arange(int(c0 * SR), int(c1 * SR)) / SR; far = np.zeros((len(u), 2), np.float32); away = np.maximum(u - 31.0, 0)
    for car, pan, near_m, pace in ((44, .30, 60., 58.), (27, -.15, 95., 62.), (14, -.45, 130., 55.), (31, .10, 170., 60.)):
        rr = near_m + pace * away; x = colour[car][5].at(15.9 + (u - c0) * (1 - pace / C)); lo = filt(x, 'low', 2600, 1)
        x = (lo + (x - lo) * np.exp(-rr / 260)) * 60 / rr; th = (1 - pan) * np.pi / 4; far += np.stack([x * np.cos(th), x * np.sin(th)], 1).astype(np.float32)
    far = .6 * far + far_field(far, .8); env = ramp(u, 30.7, 32.0) * np.clip((36.2 - u) / 4.2, 0, 1) ** 1.6
    out[int(c0 * SR):int(c0 * SR) + len(u)] += far * (.12 * env)[:, None].astype(np.float32)


def crowd(out):
    """Low noise bed for the stands. No voices, no words."""
    n = int(22.2 * SR); t = np.arange(n) / SR; lev = np.interp(t, [0, 5, 6.1, 6.14, 9.8, 9.88, 14.4, 19.2, 21.5, 22.1], [1, 1.2, 1.2, .6, .6, .7, .5, .35, .3, 0])
    for j in (0, 1):
        x = filt(np.random.default_rng(31 + j).normal(size=n), 'band', [350, 1700], 1); x /= rms(x)
        slow = smooth(np.random.default_rng(41 + j).normal(size=n // 480 + 2), 40); slow = 1 + .25 * slow / rms(slow)
        out[:n, j] += (.0085 * x * lev * np.interp(np.arange(n), np.arange(len(slow)) * 480, slow)).astype(np.float32)


# ---------------------------------------------------------------- master
def loudness(x):
    k = S.lfilter([1.53512485958697, -2.69169618940638, 1.19839281085285], [1, -1.69065929318241, .73248077421585], x, axis=0)
    k = S.lfilter([1., -2., 1.], [1, -1.99004745483398, .99007225036621], k, axis=0)
    e = np.add.reduceat((k ** 2).sum(1), np.arange(0, len(k), 4800))[:-1] / 4800; z = np.convolve(e, np.ones(4) / 4, 'valid')
    z = z[z > 10 ** ((-70 + .691) / 10)]; z = z[z > .1 * z.mean()]; return -.691 + 10 * np.log10(z.mean())


def true_peak(x): return float(max(np.abs(S.resample_poly(x[:, j], 4, 1)).max() for j in (0, 1)))


def master(x, lufs=-16., ceiling=-1.5):
    e = np.sqrt(S.lfilter([1 - np.exp(-1 / (.12 * SR))], [1, -np.exp(-1 / (.12 * SR))], (x ** 2).mean(1)) + 1e-9)     # slow ride, keeps passes above the lulls
    ref = np.percentile(e[:int(31 * SR)], 75); g = np.where(np.arange(len(x)) < 31.0 * SR, np.clip(e / ref, .1, 4), 1.) ** -.24
    g = smooth(g, .02 * SR); x = x * g[:, None]
    top = db(ceiling)
    for _ in range(4):
        x = x * db(lufs - loudness(x)); p = np.abs(x).max(1); need = np.minimum(1, .97 * top / np.maximum(p, 1e-9))
        hold = -maximum_filter1d(-need, 289); gain = smooth(hold, 48); x = x * gain[:, None]
        x = np.clip(x, -top, top)
    tp = true_peak(x)
    if tp > db(-1.2): x = x * db(-1.2) / tp
    return x


def main():
    out = np.zeros((N, 2), np.float32); colour = trackside(out); gc.collect(); onboard(out, colour); colour.clear(); gc.collect(); crowd(out)
    out[:480] *= np.linspace(0, 1, 480)[:, None]
    x = master(out.astype(np.float64)); x[int(36.3 * SR):] = 0; del out
    print('LUFS %.2f, true peak %.2f dB' % (loudness(x), 20 * np.log10(true_peak(x))))
    r = np.random.default_rng(3); d = (r.random(x.shape) - r.random(x.shape)) * (np.abs(x) > 0)
    q = np.clip(np.floor(x * 8388607 + d + .5), -8388608, 8388607).astype('<i4')
    raw = q.reshape(-1, 1).view(np.uint8).reshape(-1, 4)[:, :3].tobytes(); assert len(raw) == N * 6
    path = sys.argv[1] if len(sys.argv) > 1 else ROOT + 'data/bahrain.wav'
    import wave
    with wave.open(path, 'wb') as f: f.setnchannels(2); f.setsampwidth(3); f.setframerate(SR); f.writeframes(raw)
    print(path, N, 'samples; most memory used %d MB' % (resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024))


if __name__ == '__main__':
    main()
