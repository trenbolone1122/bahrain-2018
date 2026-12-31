"""Alternate soundtrack: build/audio/mixes/bahrain_soft.wav is build/audio/mixes/bahrain.wav with one exhaust crack at 9.74 s turned down 7 dB above 5 kHz.

Every sample outside the short window is copied bit for bit. The original is only read.
"""
import numpy as np
import scipy.signal as S

D = 'build/audio/mixes/'; SR = 48000
START, FULL, HOLD, END = 9.7345, 9.7365, 9.7440, 9.7500       # seconds: fade in, hold, fade out
CUT, ABOVE = -7.0, 5000.0


def ints(b):
    b = np.frombuffer(b, np.uint8).reshape(-1, 3); v = b[:, 0].astype(np.int32) | b[:, 1].astype(np.int32) << 8 | b[:, 2].astype(np.int32) << 16
    return np.where(v >= 1 << 23, v - (1 << 24), v).reshape(-1, 2)


raw = open(D + 'bahrain.wav', 'rb').read(); assert len(raw) == 11785004
at = raw.index(b'data') + 8; a, z = round(START * SR), round(END * SR); pad = 4800
x = ints(raw[at + (a - pad) * 6:at + (z + pad) * 6]).astype(np.float64)
high = S.sosfiltfilt(S.butter(2, ABOVE * .802, 'high', fs=SR, output='sos'), x, axis=0)      # zero phase; .802 puts the -3 dB point at 5 kHz after both passes
t = np.arange(a - pad, z + pad) / SR; e = np.interp(t, [START, FULL, HOLD, END], [0, 1, 1, 0]); e = .5 - .5 * np.cos(np.pi * e)
y = np.rint(x + (10 ** (CUT / 20) - 1) * e[:, None] * high).astype('<i4')[pad:-pad]
out = bytearray(raw); out[at + a * 6:at + z * 6] = y.reshape(-1, 1).view(np.uint8).reshape(-1, 4)[:, :3].tobytes()
open(D + 'bahrain_soft.wav', 'wb').write(out)
print('changed window %.4f to %.4f s, samples %d to %d' % (START, END, a, z - 1))
