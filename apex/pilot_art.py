"""Builds the driver's 2018-period kit artwork (P6 sRGB, v=0 at the image bottom).
Placement follows 2018 stills. Personal monogram, name, number, flag and signature are left out on purpose.
Lettering is set in open fonts that approximate the real wordmarks; only the cat silhouette is traced from a still.
Usage: python3 pilot_art.py   (writes assets/pilot_gloves.ppm)"""
import math, os
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

HERE = os.path.dirname(os.path.abspath(__file__))
F = os.path.join(HERE, '..', 'fonts', '')
FONTS = {'black': F + 'Montserrat-Black.ttf', 'blacki': F + 'Montserrat-BlackItalic.ttf', 'bold': F + 'Montserrat-Bold.ttf',
         'semi': F + 'Montserrat-SemiBold.ttf', 'med': F + 'Montserrat-Regular.ttf',
         'serif': '/usr/share/fonts/opentype/urw-base35/P052-Roman.otf', 'serifb': '/usr/share/fonts/opentype/urw-base35/P052-Bold.otf',
         'helv': '/usr/share/fonts/opentype/urw-base35/NimbusSans-Bold.otf', 'helvr': '/usr/share/fonts/opentype/urw-base35/NimbusSans-Regular.otf',
         'cond': '/usr/share/fonts/truetype/liberation/LiberationSansNarrow-Bold.ttf'}
for k, p in FONTS.items():
    if not os.path.exists(p): raise SystemExit('missing font %s: %s' % (k, p))
INK = (18, 18, 20); TEAL = (0, 161, 156); RED = (214, 24, 38); BLUE = (22, 62, 160)


def word(text, font, h, color=INK, stretch=1.0, slant=0.0, track=0.0):
    """Word as RGBA whose alpha box is exactly h pixels tall (cap height for capitals)."""
    f = ImageFont.truetype(FONTS[font], 400)
    x = 60; im = Image.new('L', (int(f.getlength(text) + 400 + 400 * track * len(text)) + 200, 640), 0); d = ImageDraw.Draw(im)
    for ch in text:
        d.text((x, 60), ch, 255, font=f); x += f.getlength(ch) + 400 * track
    im = im.crop(im.getbbox())
    if slant:
        w, hh = im.size; e = int(abs(slant) * hh)
        im = im.transform((w + e, hh), Image.AFFINE, (1, slant, -e if slant > 0 else 0, 0, 1, 0), Image.BICUBIC); im = im.crop(im.getbbox())
    w, hh = im.size; im = im.resize((max(1, int(w * h / hh * stretch)), max(1, int(h))), Image.LANCZOS)
    out = Image.new('RGBA', im.size, color + (0,)); out.putalpha(im); return out


def paint(size, draw, ss=4):
    im = Image.new('RGBA', (size[0] * ss, size[1] * ss), (0, 0, 0, 0)); draw(ImageDraw.Draw(im), ss); return im.resize(size, Image.LANCZOS)


def star(d, color=INK):
    def f(g, k):
        r = d * k / 2; c = r; w = .075 * r
        g.ellipse([w * .3, w * .3, 2 * r - w * .3, 2 * r - w * .3], outline=color + (255,), width=int(w * 1.5))
        for i in range(3):
            a = -math.pi / 2 + i * 2 * math.pi / 3
            tip = (c + .93 * r * math.cos(a), c + .93 * r * math.sin(a))
            s = [(c + .13 * r * math.cos(a + q), c + .13 * r * math.sin(a + q)) for q in (math.pi / 3, -math.pi / 3)]
            g.polygon([tip, s[0], (c, c), s[1]], fill=color + (255,))
    return paint((int(d), int(d)), f)


def drop(h, color=TEAL):
    """Petronas-style drop: ring with a counter and a pointed crown leaning right."""
    w = int(h * .80)
    def f(g, k):
        W, H = w * k, h * k; r = W * .46; cx, cy = W * .47, H - r - k
        t = [(cx + r * math.cos(a), cy + r * math.sin(a)) for a in np.linspace(math.radians(205), math.radians(-28), 60)][::-1]
        g.polygon([(W * .97, 0)] + [(cx + r * math.cos(a), cy + r * math.sin(a)) for a in np.linspace(math.radians(-18), math.radians(212), 90)], fill=color + (255,))
        g.ellipse([cx - r * .60, cy - r * .60, cx + r * .60, cy + r * .60], fill=(0, 0, 0, 0))
        g.polygon([(W * .80, H * .16), (cx - r * .20, cy - r * .62), (cx + r * .34, cy - r * .50)], fill=(0, 0, 0, 0))
        q = r * .34; g.ellipse([cx - q, cy - q + r * .10, cx + q, cy + q + r * .10], fill=color + (255,))
        g.polygon([(cx + r * .34, cy - r * .45), (cx - q * .9, cy), (cx + q, cy + r * .12)], fill=color + (255,))
    return paint((w, int(h)), f)


def cat(h, color=INK, flip=False):
    m = Image.open(os.path.join(HERE, '..', 'art', 'kit-mask.png')).convert('L')
    if flip: m = m.transpose(Image.FLIP_LEFT_RIGHT)
    m = m.resize((int(m.size[0] * h / m.size[1]), int(h)), Image.LANCZOS)
    o = Image.new('RGBA', m.size, color + (0,)); o.putalpha(m); return o


def stack(parts, gap, align='c'):
    W = max(p.size[0] for p in parts); H = sum(p.size[1] for p in parts) + int(gap) * (len(parts) - 1)
    o = Image.new('RGBA', (W, H), (0, 0, 0, 0)); y = 0
    for p in parts:
        o.alpha_composite(p, (0 if align == 'l' else (W - p.size[0]) // 2, y)); y += p.size[1] + int(gap)
    return o


def row(parts, gap):
    H = max(p.size[1] for p in parts); o = Image.new('RGBA', (sum(p.size[0] for p in parts) + int(gap) * (len(parts) - 1), H), (0, 0, 0, 0)); x = 0
    for p in parts: o.alpha_composite(p, (x, (H - p.size[1]) // 2)); x += p.size[0] + int(gap)
    return o


def amg(h):
    bars = paint((int(h * 1.7), int(h)), lambda g, k: [g.polygon([(x * h * k + .45 * h * k, 0), (x * h * k + (.45 + w) * h * k, 0), (x * h * k + w * h * k, h * k), (x * h * k, h * k)], fill=INK + (255,)) for x, w in ((0, .10), (.28, .15), (.62, .22))])
    return row([bars, word('AMG', 'blacki', h, stretch=1.45)], h * .12)


def ubs(h):
    def keys(g, k):
        s = h * k
        for a in (45, -45, 90):
            c, n = math.cos(math.radians(a)), math.sin(math.radians(a)); p = lambda t: (s / 2 + t * c * s, s / 2 - t * n * s)
            g.line([p(-.46), p(.46)], fill=INK + (255,), width=int(s * .055)); q = p(-.40); r = s * .085
            g.ellipse([q[0] - r, q[1] - r, q[0] + r, q[1] + r], outline=INK + (255,), width=int(s * .035)); q = p(.40)
            g.rectangle([q[0] - r * .8, q[1] - r * .8, q[0] + r * .8, q[1] + r * .8], fill=INK + (255,))
    return row([paint((int(h * 1.25), int(h * 1.25)), keys), word('UBS', 'serifb', h, RED)], h * .22)


def tommy(w):
    h = w * .43
    def f(g, k):
        W, H = w * k, h * k; navy = (12, 28, 66, 255)
        g.rectangle([0, 0, W, H], fill=navy); g.rectangle([0, H * .24, W / 2, H * .76], fill=(255, 255, 255, 255)); g.rectangle([W / 2, H * .24, W, H * .76], fill=(206, 17, 38, 255))
    o = paint((int(w), int(h)), f)
    for t, y in (('TOMMY', .06), ('HILFIGER', .82)):
        q = word(t, 'med', h * .12, (255, 255, 255), track=.32); q = q.resize((int(w * (.62 if t == 'TOMMY' else .80)), q.size[1]), Image.LANCZOS); o.alpha_composite(q, (int((w - q.size[0]) / 2), int(h * y)))
    return o


def hpe(h):
    box = paint((int(h * 1.35), int(h * .40)), lambda g, k: g.rectangle([0, 0, h * 1.35 * k - 1, h * .40 * k - 1], outline=(1, 169, 130, 255), width=int(h * .10 * k)))
    return stack([box, word('Hewlett Packard', 'bold', h * .50), word('Enterprise', 'med', h * .50)], h * .14, 'l')


def bose(h): return word('BOSE', 'blacki', h, stretch=1.55, slant=.16, track=-.02)
def epson(h, c=INK): return word('EPSON', 'helv', h, c, stretch=1.12)
def iwc(h): return word('IWC', 'serif', h, stretch=1.05, track=.02)


def tibco(h):
    disc = paint((int(h * 1.15), int(h * 1.15)), lambda g, k: (g.ellipse([0, 0, h * 1.15 * k - 1, h * 1.15 * k - 1], fill=INK + (255,)),
        [g.line([(h * .30 * k, h * 1.12 * k), (h * x * k, h * .06 * k)], fill=(255, 255, 255, 255), width=int(h * .035 * k)) for x in (.62, .80, .98)]))
    return row([word('TIBC', 'med', h, stretch=1.05, track=.03), disc], h * .06)


def pirelli(h):
    t = word('PIRELLI', 'black', h * .74, stretch=1.05); w = int(t.size[0] * 1.04); o = Image.new('RGBA', (w, int(h)), (0, 0, 0, 0))
    ImageDraw.Draw(o).polygon([(0, 0), (w, 0), (w, int(h * .16)), (int(h * .26), int(h * .16)), (int(h * .26), int(h)), (0, int(h))], fill=INK + (255,)); o.alpha_composite(t, (int(h * .10), int(h * .26))); return o


def wihuri(h, t='WIHURI', c=INK):
    m = paint((int(h * 1.5), int(h)), lambda g, k: [g.polygon([(x * h * k, 0), ((x + .30) * h * k, 0), ((x + .62) * h * k, h * k), ((x + .32) * h * k, h * k)], fill=c + (255,)) for x in (0, .42, .84)])
    return row([m, word(t, 'bold', h)], h * .28)


def claw(h, c=(116, 214, 32)):
    def f(g, k):
        s = h * k; rng = np.random.default_rng(4)
        for i, (x, l) in enumerate(((.12, .92), (.42, 1.0), (.72, .86))):
            n = 26; left, right = [], []
            for j in range(n + 1):
                t = j / n; w = .10 * math.sin(math.pi * min(1, t * 1.15 + .10)) * (1 - .55 * t) + .006; cx = x + .10 - .10 * t + .02 * math.sin(6 * t + i); e = .018 * rng.random()
                left.append(((cx - w - e) * s, t * l * s)); right.append(((cx + w + .018 * rng.random()) * s, t * l * s))
            g.polygon(left + right[::-1], fill=c + (255,))
    return paint((int(h), int(h)), f)


class Sheet:
    """Canvas addressed in metres; y up, origin at the lower left."""
    def __init__(s, w, h, px, bg=(255, 255, 255)): s.w, s.h, s.k = w, h, px / w; s.im = Image.new('RGBA', (px, int(round(h * s.k))), bg + (255,))
    def put(s, art, x, y, w=None, h=None, turn=0):
        f = (w * s.k / art.size[0]) if w else (h * s.k / art.size[1] if h else 1)
        a = art.resize((max(1, int(art.size[0] * f)), max(1, int(art.size[1] * f))), Image.LANCZOS)
        if turn: a = a.rotate(turn, expand=True, resample=Image.BICUBIC)
        s.im.alpha_composite(a, (int(x * s.k - a.size[0] / 2), int((s.h - y) * s.k - a.size[1] / 2)))
    def stitch(s, pts, c=(196, 194, 184), pitch=.0032, w=.0005):
        d = ImageDraw.Draw(s.im); p = np.array(pts, float); L = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        for a in np.arange(0, L[-1] - pitch, pitch):
            q = [(np.interp(v, L, p[:, 0]) * s.k, (s.h - np.interp(v, L, p[:, 1])) * s.k) for v in (a, a + pitch * .68)]; d.line(q, fill=c + (255,), width=max(1, int(w * s.k)))


def save(im, name, size):
    im = im.convert('RGB').resize(size, Image.LANCZOS); path = os.path.join(HERE, 'assets', name)
    im.save(path); print(name, im.size, round(os.path.getsize(path) / 1e6, 1), 'MB'); return im


def torso():
    # x = y_car + .27, y = .34 - s (s runs down the chest)
    s = Sheet(.54, .54, 4096); P = lambda y, a: (y + .27, .34 - a)
    s.put(word('PETRONAS', 'black', 300, stretch=1.06), *P(0, .058), w=.268)
    s.put(star(500), *P(-.078, -.078), w=.036); s.put(amg(160), *P(-.078, -.050), w=.050)
    s.put(ubs(200), *P(-.078, -.024), w=.052); s.put(word('Qualcomm', 'med', 200), *P(-.076, .006), w=.062)
    s.put(drop(400), *P(.078, -.082), h=.032); s.put(word('PETRONAS', 'black', 150, stretch=1.1), *P(.078, -.058), w=.044)
    s.put(tommy(900), *P(.076, -.032), w=.050); s.put(hpe(220), *P(.078, .004), w=.050)
    s.put(cat(500), *P(-.150, -.112), h=.026); s.put(cat(500, flip=True), *P(.150, -.112), h=.026); s.put(cat(500), *P(-.080, .205), h=.030)
    for a in (-.085, -.012, .092, .150, .208, .266, .32): s.stitch([P(y, a + .10 * y * y) for y in np.linspace(-.24, .24, 60)])
    return save(s.im, 'pilot_torso.ppm', (4096, 4096))


def sleeves():
    # each half: x = arc around the arm (.36 m), y = .72 - distance from the shoulder; centred on the outer line
    o = Image.new('RGB', (4096, 4096), (255, 255, 255))
    for i in (0, 1):
        s = Sheet(.36, .72, 2048); y = lambda d: .72 - d; c = .18
        s.put(drop(500), c, y(.078), h=.036); s.put(epson(200), c, y(.115), w=.066); s.put(bose(160), c, y(.137), w=.068)
        s.put(iwc(200) if i == 0 else pirelli(200), c, y(.160), w=.036 if i == 0 else .066); s.put(tibco(200) if i == 0 else wihuri(170), c, y(.183), w=.058 if i == 0 else .068)
        for d in (.050, .207, .262, .318, .372, .428, .482): s.stitch([(x, y(d)) for x in np.linspace(.002, .358, 40)])
        o.paste(s.im.convert('RGB').resize((2048, 4096), Image.LANCZOS), (i * 2048, 0))
    return save(o, 'pilot_sleeves.ppm', (4096, 4096))


def watch(d):
    """Pilot's watch print, dial up along +y, strap horizontal."""
    S = 1100; W = int(S * 2.3); im = Image.new('RGBA', (W, S), (0, 0, 0, 0)); g = ImageDraw.Draw(im); c = (W // 2, S // 2); k = INK + (255,); w = (255, 255, 255, 255)
    for s in (-1, 1):
        x0, x1 = c[0] + s * 400, c[0] + s * (W // 2); g.rectangle([min(x0, x1), c[1] - 205, max(x0, x1), c[1] + 205], fill=k)
        for y in (-105, 105): g.ellipse([c[0] + s * 720 - 42, c[1] + y - 42, c[0] + s * 720 + 42, c[1] + y + 42], fill=(225, 225, 222, 255))
        g.polygon([(c[0] + s * 300, c[1] - 420), (c[0] + s * 560, c[1] - 235), (c[0] + s * 560, c[1] + 235), (c[0] + s * 300, c[1] + 420)], fill=w, outline=k)
    g.rounded_rectangle([c[0] - 62, 2, c[0] + 62, 80], 18, fill=(150, 150, 148, 255), outline=k, width=5)
    for x in range(-48, 60, 16): g.line([(c[0] + x, 8), (c[0] + x, 74)], fill=k, width=4)
    for r, col in ((478, k), (472, w), (442, k), (437, w), (424, k)): g.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], fill=col)
    base = im; im = Image.new('RGBA', (W, S), (0, 0, 0, 0)); g = ImageDraw.Draw(im)  # dial upright, then a quarter turn
    P = lambda a, r: (c[0] + r * math.sin(a), c[1] - r * math.cos(a))
    for m in range(60):
        a = m * math.pi / 30; big = m % 5 == 0; g.line([P(a, 408), P(a, 352 if big else 384)], fill=w, width=17 if big else 5)
    f = ImageFont.truetype(FONTS['helv'], 82)
    for n in (1, 2, 4, 5, 7, 8, 9, 10, 11): g.text(P(n * math.pi / 6, 296), str(n), w, font=f, anchor='mm')
    g.polygon([P(0, 338), P(-.13, 268), P(.13, 268)], fill=w); q = (c[0] + 165, c[1]); g.ellipse([q[0] - 92, q[1] - 92, q[0] + 92, q[1] + 92], outline=(190, 190, 190, 255), width=4)
    for m in range(8): a = m * math.pi / 4; g.line([(q[0] + 82 * math.sin(a), q[1] - 82 * math.cos(a)), (q[0] + 66 * math.sin(a), q[1] - 66 * math.cos(a))], fill=w, width=6)
    g.line([q, (q[0] - 20, q[1] - 58)], fill=w, width=10)
    t = word('IWC', 'serif', 62, (255, 255, 255)); im.alpha_composite(t, (c[0] - t.size[0] // 2, c[1] - 205)); t = word('SCHAFFHAUSEN', 'med', 17, (255, 255, 255), track=.12); im.alpha_composite(t, (c[0] - t.size[0] // 2, c[1] - 128))
    for a, l, b in ((math.radians(305), 225, 17), (math.radians(55), 335, 14)):
        n = (math.cos(a), math.sin(a)); m = P(a, l * .72); g.polygon([c, (m[0] + n[0] * b, m[1] + n[1] * b), P(a, l), (m[0] - n[0] * b, m[1] - n[1] * b)], fill=w)
    g.line([P(math.pi, 60), P(0.4, 372)], fill=w, width=4); g.ellipse([c[0] - 15, c[1] - 15, c[0] + 15, c[1] + 15], fill=w, outline=k, width=4)
    base.alpha_composite(im.rotate(90, center=c, resample=Image.BICUBIC)); im = base
    return im


def label(px=1200):
    im = Image.new('RGBA', (px, int(px * .83)), (255, 255, 255, 255)); g = ImageDraw.Draw(im); W, H = im.size; m = int(px * .022); g.rectangle([m, m, W - m, H - m], fill=(219, 26, 36, 255)); wt = (255, 255, 255)
    for t, y in (('In compliance with FIA', .13), ('standard  8856 - 2000', .27), ('Year of manufacture 2018', .88)):
        q = word(t.replace(' ', '\u00a0'), 'helvr', H * .085, wt); q = q.resize((int(W * .86), q.size[1]), Image.LANCZOS) if q.size[0] > W * .86 else q; im.alpha_composite(q, ((W - q.size[0]) // 2, int(H * y - q.size[1] / 2)))
    q = word('PUMA', 'black', H * .15, wt); im.alpha_composite(q, (int(W * .24), int(H * .58))); q = cat(int(H * .24), wt); im.alpha_composite(q, (int(W * .56), int(H * .37))); return im


def gloves():
    """.24 m square, fingers up, read from outside: back of the left hand, back of the right hand, two cuff labels."""
    s = Sheet(.24, .24, 4096); yc, tc = .180, -.004; Y = lambda t: yc + tc - t
    s.put(watch(1), .060, Y(.004), h=.0530)
    s.put(stack([word('IWC', 'serifb', 300, (10, 10, 11)), word('SCHAFFHAUSEN', 'semi', 78, (10, 10, 11), track=.12)], 70), .180, Y(-.034), w=.044)
    s.put(cat(600), .180, Y(.016), h=.029); s.put(cat(600), .060, Y(.043), h=.024)
    for x in (.040, .110): s.put(label(), x, .060, w=.050)
    # .9 mm basket knit, multiplied in linear light into the white cloth of the two backs only (labels stay plain).
    a = np.asarray(s.im.convert('RGB')).astype(np.float32) / 255; n = a.shape[0]; lin = np.where(a <= .04045, a / 12.92, ((a + .055) / 1.055) ** 2.4)
    w = 15.36; i = np.arange(n, dtype=np.float32) / w; ix = np.floor(i).astype(int); fx = i - ix
    warp = (ix[None, :] + ix[:, None]) % 2 == 0; ac = 2 * np.where(warp, fx[None, :], fx[:, None]) - 1; f = 1 - .5 * ac * ac
    back = (np.arange(n)[:, None] < n * (1 - .115 / .24)); ink = np.clip((lin.min(2) - .45) / .35, 0, 1); f = np.where(back, 1 + (f - 1) * ink, 1)
    lin *= f[..., None]; a = np.where(lin <= .0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - .055)
    s.im = Image.fromarray((np.clip(a, 0, 1) * 255 + .5).astype(np.uint8))
    return save(s.im, 'pilot_gloves.ppm', (4096, 4096))


def helmet():
    # rows from the bottom, .25 of the sheet each: 0 visor strip, 1 side band, 2 crown/chin/jaw tiles
    o = Image.new('RGB', (4096, 2048), (255, 255, 255))
    s = Sheet(.32, .040, 4096)  # azimuth arc -.16..+.16, seen from the front: left of image is the driver's right
    s.put(word('PETRONAS', 'black', 300, stretch=1.12), .16, .0205, h=.0195)
    for x in (.036, .284): s.put(epson(200, BLUE), x, .020, h=.0115)
    o.paste(s.im.convert('RGB').resize((4096, 512), Image.LANCZOS), (0, 1536))
    s = Sheet(.16, .040, 4096, (9, 9, 10))
    s.put(word('MONSTER', 'cond', 300, (236, 238, 238), stretch=1.25, track=.04), .092, .0245, h=.0150); s.put(word('ENERGY', 'cond', 200, (116, 214, 32), stretch=1.2, track=.28), .092, .0098, h=.0062); s.put(claw(500), .024, .020, h=.030)
    o.paste(s.im.convert('RGB').resize((4096, 512), Image.LANCZOS), (0, 1024))
    for i, a in enumerate((bose(300), tibco(300), wihuri(300, 'WIPAK', (0, 132, 72)), star(900))):
        s = Sheet(.08, .040, 1024); s.put(a, .04, .02, **({'h': .034} if i == 3 else {'w': .072})); o.paste(s.im.convert('RGB').resize((1024, 512), Image.LANCZOS), (i * 1024, 512))
    return save(o, 'pilot_helmet.ppm', (4096, 2048))


if __name__ == '__main__':
    os.makedirs(os.path.join(HERE, 'assets'), exist_ok=True)
    gloves()
