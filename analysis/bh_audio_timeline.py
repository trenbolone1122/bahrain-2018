"""Car motion, revs and gears for the Bahrain sound, on the clip's live clock.

L = race time + 3.35 s: the clip time of live shot 1, continued without a break. Later live shots and the onboard
replay reach it through the picture's own race_time() in bh_clock.py.
All controls are exported from the fitted, authored paths in bh_motion.cpp.
The live pass and replay use the same car state on different clocks.
"""
import os, re
import numpy as np
from scipy.ndimage import uniform_filter1d
from bh_clock import race_time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/'
TMP = ROOT + 'build/audio/'
_cam = open(ROOT + 'apex/bh_camera.h').read()        # one clock for picture and sound
FINISH, LAG = (float(re.search(k + r'\s*=\s*([\d.]+)', _cam).group(1)) / 50 for k in ('FINISH_FRAME', 'REPLAY_LAG'))


def clocks():
    """JUMP: race time missing at the cut on frame 306. onboard(clip): the replay's clock, with the picture's four late
    one-frame corrections spread into one gentle drift, because following them exactly would bend the engine's pitch."""
    n = np.arange(2046); f = n / 50; jump = float(race_time(400, False)) + FINISH - 8.
    soft = smooth(np.where(n < 1097, 0, race_time(n, True) + FINISH - (f - LAG)), 22)
    return jump, lambda clip: clip - LAG + np.interp(clip, f, soft)


CARS = {44: 'HAM', 31: 'OCO', 27: 'HUL', 14: 'ALO', 10: 'GAS', 20: 'MAG'}
FS, T0, T1 = 4000, float(os.environ.get('BH_T0', '-1.6')), 22.9      # control rate and rendered span of L; BH_T0=-1.6 lets sound from 500 m arrive by frame 0
G = np.arange(int(round((T1 - T0) * FS)) + 1) / FS + T0
RIDE, RIDE0, RIDE1 = 440, 20.9, 34.0               # car 44 heard from on board: file number and span in clip seconds
SHOWN = {7: 1332, 6: 1347, 5: 1360, 4: 1370, 3: 1382, 2: 1402}  # first replay frame showing each gear


def smooth(x, sigma):
    """Three box averages: close to a Gaussian, and its cost does not grow with the width."""
    w = max(1, int(round(np.sqrt(4 * sigma ** 2 + 1)))) | 1; x = np.asarray(x, float)
    for _ in range(3): x = uniform_filter1d(x, w, mode='nearest')
    return x


JUMP, ONBOARD = clocks()


def picture():
    """The drawn cars, written by bh_audio_state from the film's own motion code. Empty until that file exists."""
    p = TMP + 'state_cars.csv'
    if not os.path.exists(p): return {}
    q = np.genfromtxt(p, delimiter=',', names=True); o = {}
    for car in np.unique(q['car']).astype(int):
        r = q[q['car'] == car]; o[car] = {k: np.interp(G, r['live_s'], r[k]) for k in ('s', 'd', 'speed', 'rpm', 'throttle', 'brake', 'spark', 'lock', 'active')}
        o[car]['gear'] = r['gear'][np.clip(np.searchsorted(r['live_s'], G + 1e-6) - 1, 0, len(r) - 1)].astype(int)
        o[car]['span'] = (r['live_s'][0], r['live_s'][-1])
    return o


def main():
    drawn = picture()
    for car, code in CARS.items():
        w = drawn[car]
        s, side, spark, lock = w['s'], w['d'], w['spark'], w['lock']
        vel = smooth(w['speed'] * 3.6, .02 * FS)
        acc = smooth(np.gradient(vel, 1 / FS) / 3.6, .03 * FS)
        gear = w['gear'].copy()
        shifts = []
        g = int(gear[0])
        for i, now in enumerate(G):
            if gear[i] != g and 2 <= gear[i] <= 8:
                shifts.append((now, g, int(gear[i])))
                g = int(gear[i])
            gear[i] = g
        rpm = np.maximum(w['rpm'], 4300)
        thr, brake = smooth(w['throttle'], .004 * FS), smooth(w['brake'], .004 * FS)
        ctl = np.c_[rpm, vel / 3.6, thr, brake, acc, gear, s].astype(np.float32)
        ctl.tofile(TMP + f'ctl_{car}.f32')
        np.stack([side, np.full(len(G), -1.) if spark is None else spark, np.full(len(G), -1.) if lock is None else lock], 1).astype(np.float32).tofile(TMP + f'aux_{car}.f32')
        with open(TMP + f'shift_{car}.txt', 'w') as f:
            for a, b, c in shifts: f.write(f'{a:.5f} {b} {c}\n')
        if car == 44:                              # same motion on the replay's clock, so its pitch needs no stretching
            tc = np.arange(int(round((RIDE1 - RIDE0) * FS)) + 1) / FS + RIDE0; lc = ONBOARD(tc)
            ride = np.stack([np.interp(lc, G, ctl[:, j]) for j in range(7)], 1); ride[:, 5] = gear[np.clip(np.searchsorted(G, lc), 0, len(G) - 1)]
            ride.astype(np.float32).tofile(TMP + f'ctl_{RIDE}.f32')
            with open(TMP + f'shift_{RIDE}.txt', 'w') as f:
                for a, b, c in shifts:
                    if lc[0] < a < lc[-1]: f.write(f'{np.interp(a, lc, tc):.5f} {b} {c}\n')
        print(code, len(shifts), "shifts")


if __name__ == '__main__':
    main()
