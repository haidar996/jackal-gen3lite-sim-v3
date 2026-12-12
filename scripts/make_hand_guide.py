#!/usr/bin/env python3
"""Build the hand-gesture teleoperation quick guide PDF."""

import io
import math
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageFilter, ImageFont
import numpy as np
from reportlab.lib.colors import Color, HexColor
from reportlab.lib.utils import ImageReader, simpleSplit
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas

REPO_ROOT = Path(__file__).resolve().parents[1]
OUTPUT = REPO_ROOT / 'docs' / 'hand_teleop_guide.pdf'

FONT_DIR = Path('/usr/share/fonts/truetype')
pdfmetrics.registerFont(TTFont('Lato', str(FONT_DIR / 'lato/Lato-Regular.ttf')))
pdfmetrics.registerFont(TTFont('Lato-Bold', str(FONT_DIR / 'lato/Lato-Bold.ttf')))
pdfmetrics.registerFont(TTFont('Lato-Black', str(FONT_DIR / 'lato/Lato-Black.ttf')))
pdfmetrics.registerFont(TTFont('Lato-Medium', str(FONT_DIR / 'lato/Lato-Medium.ttf')))
pdfmetrics.registerFont(TTFont('Lato-Italic', str(FONT_DIR / 'lato/Lato-Italic.ttf')))
pdfmetrics.registerFont(TTFont('Mono', str(FONT_DIR / 'dejavu/DejaVuSansMono.ttf')))
pdfmetrics.registerFont(TTFont('Mono-Bold', str(FONT_DIR / 'dejavu/DejaVuSansMono-Bold.ttf')))

INK = HexColor('#111820')
INK2 = HexColor('#33414F')
MUTED = HexColor('#72808F')
PAPER = HexColor('#F5F1EA')
CARD = HexColor('#FFFFFF')
LINE = HexColor('#E1DACF')
LINE2 = HexColor('#ECE6DC')
ACCENT = HexColor('#E8552D')
GOLD = HexColor('#E39A2B')
TEAL = HexColor('#0E9E90')
BLUE = HexColor('#2F6FED')
DARK = HexColor('#0C1118')
DARK2 = HexColor('#17202C')
RED = HexColor('#D9483B')

W, H = 595.276, 841.89
M = 46
CW = W - 2 * M


# ---------------------------------------------------------------- PIL hands
S = 2
HW = HH = 760 * S
CXP, CYP = 380, 410
SKIN_LO = (146, 88, 58)
SKIN_MID = (214, 152, 111)
SKIN_HI = (247, 210, 181)
OUTLINE = (86, 48, 31)
CREASE = (128, 74, 48)
NAIL = (252, 226, 208)
FINGERS = [
    ('index', -80, 190, 48),
    ('middle', -27, 214, 49),
    ('ring', 27, 198, 48),
    ('pinky', 80, 162, 44),
]
PW, PH = 252, 268
PALM_TOP = CYP - PH / 2 + 16


def _caps(draw, x0, y0, x1, y1, r, fill):
    draw.line([(x0, y0), (x1, y1)], fill=fill, width=int(r * 2))
    draw.ellipse([x0 - r, y0 - r, x0 + r, y0 + r], fill=fill)
    draw.ellipse([x1 - r, y1 - r, x1 + r, y1 + r], fill=fill)


def _build_mask(states, thumb='out', pinch=False):
    m = Image.new('L', (HW, HH), 0)
    d = ImageDraw.Draw(m)
    cx, cy = CXP * S, CYP * S
    pw, ph = PW * S, PH * S
    d.rounded_rectangle([cx - pw / 2, cy - ph / 2, cx + pw / 2, cy + ph / 2], radius=92 * S, fill=255)
    d.rounded_rectangle([cx - 80 * S, cy + ph / 2 - 50 * S, cx + 80 * S, cy + ph / 2 + 70 * S], radius=55 * S, fill=255)
    top = PALM_TOP * S
    for name, ox, length, width in FINGERS:
        x = cx + ox * S
        r = width / 2 * S
        if states.get(name, True):
            if pinch and name == 'index':
                _caps(d, x, top, x + 40 * S, top - 158 * S, r, 255)
            else:
                _caps(d, x, top, x, top - length * S, r, 255)
        else:
            _caps(d, x, top + 4 * S, x, top - 20 * S, r * 1.03, 255)
    tx, ty = cx - pw / 2 + 28 * S, cy + 6 * S
    if thumb == 'out':
        _caps(d, tx, ty, tx - 122 * S, ty - 152 * S, 33 * S, 255)
    elif thumb == 'pinch':
        _caps(d, tx, ty, cx - 40 * S, top - 158 * S, 31 * S, 255)
    else:
        _caps(d, tx, ty, tx + 108 * S, ty - 24 * S, 31 * S, 255)
    return m


def _skin_layer(mask):
    ys = np.linspace(0, 1, HH)[:, None]
    t = np.repeat(ys, HW, axis=1)
    hi = np.array(SKIN_HI, float)
    mid = np.array(SKIN_MID, float)
    lo = np.array(SKIN_LO, float)
    a = np.where(t < 0.5, 1, 0)[..., None]
    low = hi + (mid - hi) * np.clip(t / 0.5, 0, 1)[..., None]
    high = mid + (lo - mid) * np.clip((t - 0.5) / 0.5, 0, 1)[..., None]
    rgb = (a * low + (1 - a) * high).astype(np.uint8)
    img = Image.fromarray(rgb, 'RGB').convert('RGBA')
    h = Image.new('L', (HW, HH), 0)
    ImageDraw.Draw(h).ellipse([CXP * S - 130 * S, CYP * S - 150 * S, CXP * S + 130 * S, CYP * S + 110 * S], fill=58)
    h = h.filter(ImageFilter.GaussianBlur(55 * S))
    img = Image.composite(Image.new('RGBA', (HW, HH), (255, 242, 232, 255)), img, h)
    out = Image.new('RGBA', (HW, HH), (0, 0, 0, 0))
    out.paste(img, (0, 0), mask)
    return out


def _landmark_layer(states, thumb, pinch):
    layer = Image.new('RGBA', (HW, HH), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    cx = CXP * S
    top = PALM_TOP * S
    wrist = (cx, CYP * S + PH * S / 2 + 45 * S)
    pts = {'wrist': wrist}
    lines = []
    bases = []
    for name, ox, length, width in FINGERS:
        x = cx + ox * S
        base = (x, top + 8 * S)
        bases.append(base)
        if states.get(name, True):
            if pinch and name == 'index':
                tip = (x + 40 * S, top - 158 * S)
            else:
                tip = (x, top - length * S)
            j1 = (base[0] + (tip[0] - base[0]) * 0.45, base[1] + (tip[1] - base[1]) * 0.45)
            j2 = (base[0] + (tip[0] - base[0]) * 0.78, base[1] + (tip[1] - base[1]) * 0.78)
            pts[name] = [base, j1, j2, tip]
            lines += [(base, j1), (j1, j2), (j2, tip)]
        else:
            pts[name] = [base, base]
        lines.append((wrist, base))
    for a, b in zip(bases, bases[1:]):
        lines.append((a, b))
    tx, ty = cx - PW * S / 2 + 28 * S, CYP * S + 6 * S
    if thumb == 'out':
        ttip = (tx - 122 * S, ty - 152 * S)
    elif thumb == 'pinch':
        ttip = (cx - 40 * S, top - 158 * S)
    else:
        ttip = (tx + 108 * S, ty - 24 * S)
    tj = (tx + (ttip[0] - tx) * 0.55, ty + (ttip[1] - ty) * 0.55)
    pts['thumb'] = [(tx, ty), tj, ttip]
    lines += [((tx, ty), tj), (tj, ttip)]
    lines.append((wrist, (tx, ty)))
    for a, b in lines:
        d.line([a, b], fill=(255, 186, 84, 210), width=3 * S)
    for name, pp in pts.items():
        seq = pp if isinstance(pp, list) else [pp]
        for k, p in enumerate(seq):
            r = 6 * S if k else 5 * S
            d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=(255, 255, 255, 235))
            d.ellipse([p[0] - r + 1.6 * S, p[1] - r + 1.6 * S, p[0] + r - 1.6 * S, p[1] + r - 1.6 * S], fill=(255, 168, 64, 255))
    return layer


def render_hand(states, thumb='out', pinch=False, landmarks=False, shadow=True):
    mask = _build_mask(states, thumb, pinch)
    outline = ImageChops.subtract(mask.filter(ImageFilter.MaxFilter(9)), mask)
    base = _skin_layer(mask)
    base = Image.composite(Image.new('RGBA', (HW, HH), OUTLINE + (255,)), base, outline)

    detail = Image.new('RGBA', (HW, HH), (0, 0, 0, 0))
    d = ImageDraw.Draw(detail)
    cx = CXP * S
    top = PALM_TOP * S
    for name, ox, length, width in FINGERS:
        x = cx + ox * S
        if not states.get(name, True):
            continue
        if pinch and name == 'index':
            tipx, tipy = x + 40 * S, top - 158 * S
            dx, dy = tipx - x, tipy - top
        else:
            tipx, tipy = x, top - length * S
            dx, dy = 0, -(length * S)
        for f in (0.42, 0.68):
            py = top + dy * f
            d.line([(x + dx * f - width * 0.32 * S, py), (x + dx * f + width * 0.32 * S, py)],
                   fill=CREASE + (70,), width=2 * S)
        nx, ny = x + dx * 0.96, top + dy * 0.96
        d.ellipse([nx - width * 0.22 * S, ny - width * 0.26 * S,
                   nx + width * 0.22 * S, ny + width * 0.20 * S], fill=NAIL + (150,))
    tx, ty = cx - PW * S / 2 + 28 * S, CYP * S + 6 * S
    if thumb == 'out':
        ex, ey = tx - 122 * S, ty - 152 * S
        d.line([(tx + (ex - tx) * 0.5, ty + (ey - ty) * 0.5),
                (tx + (ex - tx) * 0.5 - 18 * S, ty + (ey - ty) * 0.5 + 18 * S)],
               fill=CREASE + (55,), width=2 * S)
        d.ellipse([ex - 15 * S, ey - 16 * S, ex + 15 * S, ey + 12 * S], fill=NAIL + (140,))
    for name, ox, length, width in FINGERS:
        x = cx + ox * S
        yb = top + 6 * S
        d.arc([x - width * 0.42 * S, yb - 16 * S, x + width * 0.42 * S, yb + 16 * S],
              200, 340, fill=CREASE + (80,), width=3 * S)
    base = Image.alpha_composite(base, detail)

    if landmarks:
        base = Image.alpha_composite(base, _landmark_layer(states, thumb, pinch))

    if shadow:
        sh = Image.new('RGBA', (HW, HH), (0, 0, 0, 0))
        sh.paste((45, 30, 22, 72), (0, 0), mask)
        sh = sh.filter(ImageFilter.GaussianBlur(16 * S))
        canvas_img = Image.new('RGBA', (HW, HH), (0, 0, 0, 0))
        canvas_img.alpha_composite(sh, (10 * S, 18 * S))
        canvas_img.alpha_composite(base)
        base = canvas_img
    return base


PATTERNS = {
    'neutral': ({'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, 'out', False),
    'fist': ({'index': 0, 'middle': 0, 'ring': 0, 'pinky': 0}, 'fold', False),
    'pinch': ({'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}, 'pinch', True),
    'index': ({'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}, 'fold', False),
    'index_middle': ({'index': 1, 'middle': 1, 'ring': 0, 'pinky': 0}, 'fold', False),
    'three': ({'index': 1, 'middle': 1, 'ring': 1, 'pinky': 0}, 'fold', False),
    'four': ({'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, 'fold', False),
    'five': ({'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, 'out', False),
    'thumb_index': ({'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}, 'out', False),
}

HANDS = {}
for _name, (_states, _thumb, _pinch) in PATTERNS.items():
    HANDS[_name] = render_hand(_states, thumb=_thumb, pinch=_pinch).crop(
        (int(30 * S), int(30 * S), int(730 * S), int(730 * S)))
HANDS['cover'] = render_hand(PATTERNS['five'][0], thumb='out', landmarks=True).crop(
    (int(20 * S), int(20 * S), int(740 * S), int(740 * S)))
HANDS['cover'] = HANDS['cover'].rotate(-7, expand=True, resample=Image.BICUBIC)


EMOJI_FONT = ImageFont.truetype('/usr/share/fonts/truetype/noto/NotoColorEmoji.ttf', 109)


def emoji_rgba(char, px=760):
    tile = Image.new('RGBA', (160, 160), (0, 0, 0, 0))
    ImageDraw.Draw(tile).text((10, 10), char, font=EMOJI_FONT, embedded_color=True)
    bbox = tile.getbbox()
    tile = tile.crop(bbox)
    return tile.resize((px, px), Image.LANCZOS)


def emoji_skin(img):
    g = np.asarray(img.convert('L'), dtype=np.float32) / 255.0
    alpha = np.asarray(img.split()[-1], dtype=np.uint8)
    g3 = g[..., None]
    lo = np.array(SKIN_LO, float)
    mid = np.array(SKIN_MID, float)
    hi = np.array(SKIN_HI, float)
    low = lo + (mid - lo) * np.clip(g3 / 0.5, 0, 1)
    high = mid + (hi - mid) * np.clip((g3 - 0.5) / 0.5, 0, 1)
    out = np.where(g3 < 0.5, low, high)
    return Image.fromarray(np.dstack([out, alpha]).astype(np.uint8), 'RGBA')


def emoji_hand(char):
    img = emoji_skin(emoji_rgba(char))
    pad = 40
    canvas_img = Image.new('RGBA', (img.width + 2 * pad, img.height + 2 * pad), (0, 0, 0, 0))
    shadow = Image.new('RGBA', canvas_img.size, (0, 0, 0, 0))
    shadow.paste((45, 30, 22, 70), (pad + 10, pad + 16), img)
    shadow = shadow.filter(ImageFilter.GaussianBlur(14))
    canvas_img.alpha_composite(shadow)
    canvas_img.alpha_composite(img, (pad, pad))
    return canvas_img


HANDS['pinch'] = emoji_hand('\U0001F90F')
HANDS['fist'] = emoji_hand('\u270A')


# ---------------------------------------------------------------- helpers
def col(h):
    return HexColor(h)


def round_rect(c, x, y, w, h, r, fill=None, stroke=None, lw=0.8, alpha=None):
    if fill is not None:
        c.setFillColor(fill)
        if alpha is not None:
            c.setFillAlpha(alpha)
    if stroke is not None:
        c.setStrokeColor(stroke)
        c.setLineWidth(lw)
    c.roundRect(x, y, w, h, r, stroke=1 if stroke is not None else 0, fill=1 if fill is not None else 0)
    c.setFillAlpha(1)


def text(c, x, y, s, font='Lato', size=10, color=INK, align='left', tracking=0):
    c.setFont(font, size)
    c.setFillColor(color)
    if tracking:
        width = pdfmetrics.stringWidth(s, font, size) + tracking * max(len(s) - 1, 0)
        if align == 'center':
            x -= width / 2
        elif align == 'right':
            x -= width
        cx = x
        for ch in s:
            c.drawString(cx, y, ch)
            cx += pdfmetrics.stringWidth(ch, font, size) + tracking
        return
    if align == 'center':
        c.drawCentredString(x, y, s)
    elif align == 'right':
        c.drawRightString(x, y, s)
    else:
        c.drawString(x, y, s)


def para(c, x, y, w, s, font='Lato', size=10, color=INK, leading=14, align='left'):
    for line in simpleSplit(s, font, size, w):
        text(c, x, y, line, font, size, color, align)
        y -= leading
    return y


def image(c, pil, cx, cy, w, h, mask=True):
    buf = io.BytesIO()
    pil.save(buf, format='PNG')
    buf.seek(0)
    c.drawImage(ImageReader(buf), cx - w / 2, cy - h / 2, w, h,
                preserveAspectRatio=True, mask='auto' if mask else None)


def arrow(c, x1, y1, x2, y2, color=ACCENT, width=2.2, head=8):
    c.setStrokeColor(color)
    c.setFillColor(color)
    c.setLineWidth(width)
    c.setLineCap(1)
    ang = math.atan2(y2 - y1, x2 - x1)
    bx = x2 - head * math.cos(ang)
    by = y2 - head * math.sin(ang)
    c.line(x1, y1, bx, by)
    p = c.beginPath()
    p.moveTo(x2, y2)
    p.lineTo(x2 - head * math.cos(ang - 0.45), y2 - head * math.sin(ang - 0.45))
    p.lineTo(x2 - head * math.cos(ang + 0.45), y2 - head * math.sin(ang + 0.45))
    p.close()
    c.drawPath(p, stroke=0, fill=1)
    c.setLineCap(0)


def chip(c, x, y, w, h, label, fill, fg=CARD, size=8, font='Lato-Bold', stroke=None):
    round_rect(c, x, y, w, h, h / 2, fill=fill, stroke=stroke, lw=0.8)
    text(c, x + w / 2, y + h / 2 - size * 0.34, label, font, size, fg, 'center')


def kicker(c, x, y, s, color=MUTED):
    text(c, x, y, s.upper(), 'Lato-Bold', 7.6, color, tracking=1.6)


def header(c, page, label):
    kicker(c, M, H - 38, 'JACKAL J100  ·  GEN3 LITE  ·  HAND TELEOP', MUTED)
    text(c, W - M, H - 38, '%02d / 06' % page, 'Lato-Bold', 8, MUTED, 'right')
    c.setStrokeColor(LINE)
    c.setLineWidth(0.7)
    c.line(M, H - 50, W - M, H - 50)
    if label:
        text(c, M, H - 72, label, 'Lato-Bold', 16, ACCENT)


def footer(c, dark=False):
    color = col('#5B6775') if not dark else col('#5C6A7A')
    c.setStrokeColor(col('#2A3542') if dark else LINE)
    c.setLineWidth(0.6)
    c.line(M, 32, W - M, 32)
    text(c, M, 20, 'Hand gesture teleoperation  ·  operator quick guide', 'Lato', 7.4, color)
    text(c, W - M, 20, 'v1.0  ·  Week 4', 'Lato', 7.4, color, 'right')


def paper_bg(c):
    c.setFillColor(PAPER)
    c.rect(0, 0, W, H, stroke=0, fill=1)


def dark_bg(c):
    steps = 120
    for i in range(steps):
        t = i / (steps - 1)
        r = 12 + (23 - 12) * t
        g = 17 + (32 - 17) * t
        b = 24 + (44 - 24) * t
        c.setFillColor(Color(r / 255, g / 255, b / 255))
        c.rect(0, H * i / steps, W, H / steps + 1, stroke=0, fill=1)


def glow(c, cx, cy, radius, color=GOLD, steps=26, max_alpha=0.05):
    for i in range(steps, 0, -1):
        r = radius * i / steps
        c.setFillColor(color)
        c.setFillAlpha(max_alpha * (1 - i / steps) + 0.004)
        c.circle(cx, cy, r, stroke=0, fill=1)
    c.setFillAlpha(1)


def finger_chips(c, x, y, states, size=15, gap=4):
    names = [('T', 'thumb'), ('I', 'index'), ('M', 'middle'), ('R', 'ring'), ('P', 'pinky')]
    for i, (letter, key) in enumerate(names):
        on = states.get(key, False)
        bx = x + i * (size + gap)
        fill = TEAL if on else col('#FFFFFF')
        stroke = None if on else col('#D8D1C6')
        fg = CARD if on else MUTED
        round_rect(c, bx, y, size, size, 5, fill=fill, stroke=stroke, lw=0.9)
        text(c, bx + size / 2, y + size / 2 - 3.2, letter, 'Lato-Bold', 7.5, fg, 'center')


# ---------------------------------------------------------------- pages
def page_cover(c):
    dark_bg(c)
    c.setStrokeColor(col('#27313D'))
    c.setLineWidth(0.5)
    for gx in range(0, int(W) + 1, 40):
        c.line(gx, 0, gx, H)
    for gy in range(0, int(H) + 1, 40):
        c.line(0, gy, W, gy)
    glow(c, W - 170, H - 430, 250, GOLD, max_alpha=0.06)
    c.setStrokeColor(col('#3A4656'))
    c.setLineWidth(0.7)
    for r in (120, 170, 225):
        c.circle(W - 170, H - 400, r, stroke=1, fill=0)

    image(c, HANDS['cover'], W - 172, H - 420, 360, 360)

    kicker(c, M, H - 118, 'OPERATOR QUICK GUIDE', GOLD)
    text(c, M, H - 176, 'Hand Gesture', 'Lato-Black', 45, CARD)
    text(c, M, H - 224, 'Teleoperation', 'Lato-Black', 45, GOLD)
    text(c, M, H - 262, 'Jackal J100  ·  Kinova Gen3 Lite', 'Lato-Bold', 13, col('#9FB0C0'))
    para(c, M, H - 300, 260,
         'One right hand drives the base and gripper. One left hand drives the arm. '
         'Two fists stop everything.', 'Lato', 11.5, col('#C6D0DA'), 17)

    items = [('RIGHT HAND', 'Base + gripper', TEAL), ('LEFT HAND', 'Arm', BLUE), ('BOTH FISTS', 'Stop all', RED)]
    y = H - 420
    for name, sub, color in items:
        c.setFillColor(color)
        c.circle(M + 4, y + 5, 3.2, stroke=0, fill=1)
        text(c, M + 15, y, name, 'Lato-Bold', 8.6, CARD)
        text(c, M + 15, y - 13, sub, 'Lato', 9.6, col('#9FB0C0'))
        y -= 42

    text(c, M, 78, 'Camera-space gestures  ·  MediaPipe hand landmarks  ·  25 Hz publish loop',
         'Lato', 8, col('#7C8A99'))
    text(c, M, 58, 'December 2026', 'Lato-Bold', 8, GOLD)


def page_basics(c):
    paper_bg(c)
    header(c, 2, 'Two hands, two jobs')
    para(c, M, H - 94, CW,
         'The operator faces the camera. The right hand is a virtual joystick and a gripper switch. '
         'The left hand selects one arm axis at a time.', 'Lato', 9.8, INK2, 13)

    card_y, card_h = 428, 266
    gap = 14
    cw = (CW - gap) / 2
    cards = [
        ('RIGHT HAND', 'Base + gripper', TEAL, 'neutral', [
            'Move the palm to drive the base',
            'Pinch thumb + index to close the gripper',
            'Fist stops the base (arm keeps working)',
        ]),
        ('LEFT HAND', 'Arm', BLUE, 'five', [
            'Raise or lower to choose the sign',
            'Finger pattern selects the axis',
            'Fist gives no arm motion',
        ]),
    ]
    for i, (title, sub, color, hand_name, bullets) in enumerate(cards):
        x = M + i * (cw + gap)
        round_rect(c, x, card_y, cw, card_h, 16, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, card_y + card_h - 4, cw, 4, stroke=0, fill=1)
        image(c, HANDS[hand_name], x + cw / 2, card_y + card_h - 104, 112, 112)
        text(c, x + 20, card_y + 82, title, 'Lato-Black', 13, INK)
        text(c, x + 20, card_y + 65, sub, 'Lato-Bold', 9.5, color)
        yy = card_y + 44
        for b in bullets:
            c.setFillColor(color)
            c.circle(x + 23, yy + 3, 1.8, stroke=0, fill=1)
            para(c, x + 30, yy + 5, cw - 48, b, 'Lato', 8.8, INK2, 11)
            yy -= 20

    panel_y, panel_h = 212, 196
    round_rect(c, M, panel_y, CW, panel_h, 16, fill=col('#FFFFFF'), stroke=LINE)
    text(c, M + 22, panel_y + panel_h - 30, 'Before you start', 'Lato-Black', 15, INK)
    steps = [
        'Stand an arm\u2019s length from the camera and keep both hands in frame.',
        'Show both hands and press C. The yellow cross marks the neutral palm position.',
        'The view is mirrored, so left and right match what you see on screen.',
        'Keep the wrist and fingertips visible; loose sleeves can confuse the tracker.',
    ]
    yy = panel_y + panel_h - 55
    for i, s in enumerate(steps):
        c.setFillColor(GOLD)
        c.circle(M + 30, yy + 3.5, 8, stroke=0, fill=1)
        text(c, M + 30, yy, str(i + 1), 'Lato-Black', 9, CARD, 'center')
        para(c, M + 48, yy + 5, CW - 80, s, 'Lato', 9.2, INK2, 12)
        yy -= 34

    leg_y, leg_h = 94, 104
    round_rect(c, M, leg_y, CW, leg_h, 14, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 22, leg_y + leg_h - 24, 'Signal legend', 'Lato-Bold', 10, INK)
    chips = [('+  positive / forward', TEAL), ('\u2212  negative / back', ACCENT), ('0  deadzone', MUTED), ('\u2715  stop', RED)]
    cx = M + 22
    for label, color in chips:
        w = pdfmetrics.stringWidth(label, 'Lato-Bold', 8) + 18
        chip(c, cx, leg_y + leg_h - 48, w, 17, label, None, color, 8, 'Lato-Bold', stroke=col('#D8D1C6'))
        cx += w + 9
    text(c, M + 22, leg_y + 18,
         'No fresh gesture for 0.25 s  \u2192  the node publishes zeros automatically (watchdog).',
         'Lato', 8.4, MUTED)

    tip_y, tip_h = 44, 40
    round_rect(c, M, tip_y, CW, tip_h, 12, fill=col('#121A24'), stroke=None)
    text(c, M + 18, tip_y + 24, 'CAMERA', 'Lato-Bold', 7, GOLD, tracking=1.2)
    tips = ['Good, even light', 'Plain background', 'Hands inside frame', 'About one metre back']
    cx = M + 74
    for t in tips:
        c.setFillColor(TEAL)
        c.circle(cx, tip_y + 21, 2, stroke=0, fill=1)
        text(c, cx + 8, tip_y + 18, t, 'Lato', 8, col('#C6D0DA'))
        cx += pdfmetrics.stringWidth(t, 'Lato', 8) + 34
    footer(c)


AXES = [
    ('x', 'Forward', 'index', {'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0, 'thumb': 0}, 'linear.x  +'),
    ('y', 'Left', 'index + middle', {'index': 1, 'middle': 1, 'ring': 0, 'pinky': 0, 'thumb': 0}, 'linear.y  +'),
    ('z', 'Up', 'index + middle + ring', {'index': 1, 'middle': 1, 'ring': 1, 'pinky': 0, 'thumb': 0}, 'linear.z  +'),
    ('roll', 'Roll', 'index + middle + ring + pinky', {'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1, 'thumb': 0}, 'angular.x  +'),
    ('pitch', 'Pitch', 'all five fingers', {'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1, 'thumb': 1}, 'angular.y  +'),
    ('yaw', 'Yaw', 'thumb + index', {'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0, 'thumb': 1}, 'angular.z  +'),
]


def page_base(c):
    paper_bg(c)
    header(c, 3, 'Base \u2014 the palm joystick')
    para(c, M, H - 94, CW,
         'Use the right hand palm as a 2D joystick around the calibrated neutral cross. '
         'Height drives forward/back; sideways drives turn. The two axes stop independently.',
         'Lato', 9.8, INK2, 13)

    card_x, card_y, card_w, card_h = M, 320, 306, 398
    round_rect(c, card_x, card_y, card_w, card_h, 18, fill=CARD, stroke=LINE)

    pad_cx, pad_cy = card_x + card_w / 2, card_y + 232
    pad_r = 100
    c.setFillColor(col('#F7F3EC'))
    c.circle(pad_cx, pad_cy, pad_r + 16, stroke=0, fill=1)
    c.setStrokeColor(col('#DCD3C6'))
    c.setLineWidth(0.7)
    c.setDash(2, 3)
    c.circle(pad_cx, pad_cy, pad_r * 0.22, stroke=1, fill=0)
    c.setDash()
    c.setStrokeColor(LINE)
    c.line(pad_cx - pad_r - 10, pad_cy, pad_cx + pad_r + 10, pad_cy)
    c.line(pad_cx, pad_cy - pad_r - 10, pad_cx, pad_cy + pad_r + 10)
    c.setFillColor(col('#C9A77E'))
    c.circle(pad_cx, pad_cy, 2.4, stroke=0, fill=1)

    image(c, HANDS['neutral'], pad_cx, pad_cy, 92, 92)

    off = 72
    labels = [
        (0, off, 'FORWARD', 'linear.x  +', GOLD),
        (0, -off, 'BACK', 'linear.x  \u2212', ACCENT),
        (off, 0, 'TURN RIGHT', 'angular.z  \u2212', ACCENT),
        (-off, 0, 'TURN LEFT', 'angular.z  +', TEAL),
    ]
    for dx, dy, name, field, color in labels:
        hx, hy = pad_cx + dx, pad_cy + dy
        image(c, HANDS['neutral'], hx, hy, 48, 48)
        sx = 1 if dx > 0 else (-1 if dx < 0 else 0)
        sy = 1 if dy > 0 else (-1 if dy < 0 else 0)
        reach = 38 if dx == 0 else 47
        arrow(c, hx + sx * 23, hy + sy * 23, hx + sx * reach, hy + sy * reach, color, 2.0, 7)
        tx = hx
        if dy > 0:
            ty, fy = hy + 58, hy + 47
        elif dy < 0:
            ty, fy = hy - 52, hy - 63
        else:
            ty, fy = hy - 32, hy - 41
        text(c, tx, ty, name, 'Lato-Bold', 7.6, color, 'center')
        text(c, tx, fy, field, 'Mono', 6.6, MUTED, 'center')

    text(c, card_x + 20, card_y + 28, 'Yellow cross = neutral. Recalibrate with C.',
         'Lato', 8.2, MUTED)
    text(c, card_x + 20, card_y + 14, 'Deadzone 4% of frame  ·  full speed at 20%.',
         'Lato', 8.2, MUTED)

    side_x = card_x + card_w + 14
    side_w = W - M - side_x
    round_rect(c, side_x, 470, side_w, 248, 14, fill=CARD, stroke=LINE)
    text(c, side_x + 16, 688, 'Sign table', 'Lato-Black', 13, INK)
    rows = [
        ('Palm up', 'linear.x  +', 'forward', TEAL),
        ('Palm down', 'linear.x  \u2212', 'backward', ACCENT),
        ('Palm right', 'angular.z  \u2212', 'turn right', ACCENT),
        ('Palm left', 'angular.z  +', 'turn left', TEAL),
        ('Fist', 'zero', 'base stop', RED),
    ]
    yy = 664
    for name, field, robot, color in rows:
        c.setFillColor(color)
        c.circle(side_x + 20, yy + 3, 2, stroke=0, fill=1)
        text(c, side_x + 28, yy, name, 'Lato-Bold', 8.4, INK)
        text(c, side_x + 28, yy - 12, field, 'Mono', 7.2, MUTED)
        text(c, side_x + side_w - 14, yy, robot, 'Lato', 8.2, INK2, 'right')
        c.setStrokeColor(LINE2)
        c.line(side_x + 16, yy - 22, side_x + side_w - 16, yy - 22)
        yy -= 39

    round_rect(c, side_x, 318, side_w, 138, 14, fill=col('#121A24'), stroke=None)
    kicker(c, side_x + 16, 434, 'TUNING', GOLD)
    tune = [('Deadzone', '4%'), ('Full scale', '20%'), ('Linear', '0.5 m/s'), ('Angular', '1.0 rad/s')]
    yy = 410
    for k, v in tune:
        text(c, side_x + 16, yy, k, 'Lato', 8.4, col('#AEBBC8'))
        text(c, side_x + side_w - 16, yy, v, 'Mono-Bold', 8.6, CARD, 'right')
        yy -= 22
    text(c, side_x + 16, 330, 'linear_speed  /  angular_speed', 'Mono', 6.4, col('#7C8A99'))

    round_rect(c, M, 238, CW, 64, 14, fill=col('#FBF8F2'), stroke=LINE2)
    c.setFillColor(ACCENT)
    c.rect(M, 238, 4, 64, stroke=0, fill=1)
    text(c, M + 18, 280, 'Fist = base stop', 'Lato-Bold', 10, INK)
    para(c, M + 18, 265, CW - 40,
         'Close the right hand into a fist to zero base motion. The left hand can keep moving the arm. '
         'Both fists trigger a full stop.', 'Lato', 8.6, INK2, 11)

    round_rect(c, M, 108, CW, 108, 14, fill=col('#FFFFFF'), stroke=LINE)
    text(c, M + 22, 192, '60-second drill', 'Lato-Bold', 12, INK)
    text(c, M + CW - 22, 192, 'try it before you drive', 'Lato-Italic', 8, MUTED, 'right')
    drill = [('1', 'Palm up', 'forward'), ('2', 'Palm right', 'turn right'), ('3', 'Fist', 'base stop')]
    bw = (CW - 44) / 3
    for i, (num, name, sub) in enumerate(drill):
        bx = M + 22 + i * bw
        c.setFillColor(GOLD)
        c.circle(bx + 8, 159, 8, stroke=0, fill=1)
        text(c, bx + 8, 155.6, num, 'Lato-Black', 8, CARD, 'center')
        text(c, bx + 22, 162, name, 'Lato-Bold', 9, INK)
        text(c, bx + 22, 148, sub, 'Lato', 8, MUTED)
        if i < 2:
            c.setStrokeColor(LINE2)
            c.line(bx + bw - 10, 138, bx + bw - 10, 180)
    footer(c)


def page_arm(c):
    paper_bg(c)
    header(c, 4, 'Arm \u2014 height picks the sign')
    para(c, M, H - 94, CW,
         'The left hand chooses one axis with a finger pattern, then the hand height sets the sign: '
         'raised = +1, lowered = \u22121, level = hold. One axis at a time.',
         'Lato', 9.8, INK2, 13)

    strip_y, strip_h = 620, 96
    round_rect(c, M, strip_y, CW, strip_h, 14, fill=col('#FBF8F2'), stroke=LINE2)
    image(c, HANDS['five'], M + 82, strip_y + strip_h / 2, 76, 76)
    arrow(c, M + 118, strip_y + 48, M + 118, strip_y + 74, TEAL, 2.2, 7)
    text(c, M + 132, strip_y + 62, 'RAISE  \u2192  +1', 'Lato-Bold', 9, TEAL)
    text(c, M + 132, strip_y + 48, 'along the selected axis', 'Lato', 8, MUTED)

    c.setStrokeColor(LINE)
    c.line(W / 2, strip_y + 16, W / 2, strip_y + strip_h - 16)

    image(c, HANDS['five'], W / 2 + 82, strip_y + strip_h / 2, 76, 76)
    arrow(c, W / 2 + 118, strip_y + 48, W / 2 + 118, strip_y + 22, ACCENT, 2.2, 7)
    text(c, W / 2 + 132, strip_y + 62, 'LOWER  \u2192  \u22121', 'Lato-Bold', 9, ACCENT)
    text(c, W / 2 + 132, strip_y + 48, 'along the selected axis', 'Lato', 8, MUTED)

    grid_top = 596
    cols = 2
    rows = 3
    gap = 13
    cw = (CW - gap) / cols
    ch = (grid_top - 118 - gap * (rows - 1)) / rows
    for i, (axis, direction, fingers, states, field) in enumerate(AXES):
        r, col_i = divmod(i, cols)
        x = M + col_i * (cw + gap)
        y = grid_top - (r + 1) * ch - r * gap
        round_rect(c, x, y, cw, ch, 14, fill=CARD, stroke=LINE)
        c.setFillColor(BLUE if i < 3 else GOLD)
        c.rect(x, y + ch - 3, cw, 3, stroke=0, fill=1)
        img_key = {0: 'index', 1: 'index_middle', 2: 'three', 3: 'four', 4: 'five', 5: 'thumb_index'}[i]
        image(c, HANDS[img_key], x + 58, y + ch / 2 + 4, ch - 44, ch - 44)
        text(c, x + 122, y + ch - 34, axis, 'Lato-Black', 20, INK)
        text(c, x + 122 + pdfmetrics.stringWidth(axis, 'Lato-Black', 20) + 8, y + ch - 34,
             '\u2192 ' + direction, 'Lato-Bold', 9, MUTED)
        yy = y + ch - 52
        text(c, x + 122, yy, field, 'Mono-Bold', 8.2, BLUE if i < 3 else GOLD)
        finger_chips(c, x + 122, y + 20, states, 14, 3)
        text(c, x + 122 + 5 * 17, y + 25, 'fingers', 'Lato', 7.2, MUTED)

    text(c, M, 104, 'T h u m b  ·  I n d e x  ·  M i d d l e  ·  R i n g  ·  P i n k y',
         'Lato', 7.2, MUTED)
    text(c, W - M, 104, '+axis follows ROS REP-103 in arm_0_base_link', 'Lato', 7.2, MUTED, 'right')
    footer(c)


def page_stop(c):
    paper_bg(c)
    header(c, 5, 'Gripper & emergency stops')
    para(c, M, H - 94, CW,
         'Pinch to close, release to open. Any sign of trouble is met with a deterministic stop: '
         'fists, lost hands, stale commands, or quitting the node.',
         'Lato', 9.8, INK2, 13)

    gap = 14
    cw = (CW - gap) / 2
    card_y, card_h = 396, 320

    round_rect(c, M, card_y, cw, card_h, 16, fill=CARD, stroke=LINE)
    c.setFillColor(TEAL)
    c.rect(M, card_y + card_h - 3, cw, 3, stroke=0, fill=1)
    text(c, M + 20, card_y + card_h - 32, 'Gripper \u2014 pinch', 'Lato-Black', 15, INK)
    image(c, HANDS['pinch'], M + cw / 2, card_y + card_h - 128, 160, 160)

    bar_x, bar_y, bar_w = M + 22, card_y + 78, cw - 44
    c.setFillColor(col('#EFE9DF'))
    round_rect(c, bar_x, bar_y, bar_w, 12, 6, fill=col('#EFE9DF'))
    c.setFillColor(TEAL)
    round_rect(c, bar_x, bar_y, bar_w * 0.35, 12, 6, fill=TEAL)
    c.setFillColor(GOLD)
    round_rect(c, bar_x + bar_w * 0.60, bar_y, bar_w * 0.40, 12, 6, fill=GOLD)
    text(c, bar_x + bar_w * 0.17, bar_y + 22, 'CLOSE', 'Lato-Bold', 8, TEAL, 'center')
    text(c, bar_x + bar_w * 0.17, bar_y - 12, '< 0.35', 'Mono', 7, MUTED, 'center')
    text(c, bar_x + bar_w * 0.80, bar_y + 22, 'OPEN', 'Lato-Bold', 8, GOLD, 'center')
    text(c, bar_x + bar_w * 0.80, bar_y - 12, '> 0.60', 'Mono', 7, MUTED, 'center')
    text(c, M + 20, card_y + 46, 'Position: close 0.8  ·  open 0.0  ·  effort 10.0',
         'Lato', 8.2, INK2)
    text(c, M + 20, card_y + 30, 'Hysteresis holds the last state between thresholds.',
         'Lato', 8.2, MUTED)

    x2 = M + cw + gap
    round_rect(c, x2, card_y, cw, card_h, 16, fill=col('#121A24'), stroke=None)
    c.setFillColor(RED)
    c.rect(x2, card_y + card_h - 3, cw, 3, stroke=0, fill=1)
    text(c, x2 + 20, card_y + card_h - 32, 'Stop & safety', 'Lato-Black', 15, CARD)
    image(c, HANDS['fist'], x2 + cw - 56, card_y + card_h - 70, 70, 70)
    rules = [
        ('Right fist', 'base stop only'),
        ('Both fists', 'stop all'),
        ('Hands lost > 0.15 s', 'stop all'),
        ('No gesture > 0.25 s', 'zeros (watchdog)'),
        ('Q / Ctrl-C', 'zeros, then quit'),
    ]
    yy = card_y + card_h - 96
    for k, v in rules:
        c.setFillColor(RED if 'stop' in v else GOLD)
        c.circle(x2 + 24, yy + 3, 2, stroke=0, fill=1)
        text(c, x2 + 32, yy, k, 'Lato-Bold', 8.6, CARD)
        text(c, x2 + 32, yy - 12, v, 'Lato', 8, col('#AEBBC8'))
        yy -= 35
    text(c, x2 + 20, card_y + 22, 'lost_timeout 0.15 s  ·  command_timeout 0.25 s',
         'Mono', 6.4, col('#7C8A99'))

    round_rect(c, M, 282, CW, 96, 14, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 22, 356, 'What happens when tracking drops', 'Lato-Bold', 11, INK)
    stages = [
        ('0.00 s', 'Gesture lost', 'last command held'),
        ('0.15 s', 'Both hands gone', 'stop_all published'),
        ('0.25 s', 'No fresh command', 'base + arm zeros'),
        ('always', 'Watchdog', '20\u201325 Hz safety'),
    ]
    bw = (CW - 44) / len(stages)
    for i, (t, title, sub) in enumerate(stages):
        bx = M + 22 + i * bw
        c.setFillColor([TEAL, ACCENT, RED, GOLD][i])
        c.circle(bx + 6, 326, 4.5, stroke=0, fill=1)
        if i < len(stages) - 1:
            c.setStrokeColor(LINE)
            c.setLineWidth(1)
            c.line(bx + 12, 326, bx + bw - 2, 326)
        text(c, bx + 16, 322, t, 'Mono-Bold', 7.2, MUTED)
        text(c, bx + 16, 308, title, 'Lato-Bold', 8.4, INK)
        text(c, bx + 16, 294, sub, 'Lato', 7.6, INK2)

    round_rect(c, M, 118, CW, 144, 14, fill=CARD, stroke=LINE)
    text(c, M + 22, 238, 'If something feels wrong', 'Lato-Bold', 11, INK)
    recovery = [
        ('Both fists first', 'stops base and arm', RED),
        ('Hands back in frame', 'tracking resumes', TEAL),
        ('Press R', 'reset the classifier', GOLD),
        ('Press Q', 'send zeros, then quit', ACCENT),
    ]
    col_w = (CW - 44) / 2
    for i, (title, sub, color) in enumerate(recovery):
        bx = M + 22 + (i % 2) * col_w
        by = 204 if i < 2 else 170
        c.setFillColor(color)
        c.circle(bx + 4, by + 3, 4, stroke=0, fill=1)
        text(c, bx + 16, by, title, 'Lato-Bold', 9, INK)
        text(c, bx + 16, by - 13, sub, 'Lato', 8, MUTED)

    footer(c)


def page_reference(c):
    paper_bg(c)
    header(c, 6, 'One-page cheat sheet')
    para(c, M, H - 94, CW,
         'Every mapping in one place. Keep this page next to the operator.',
         'Lato', 9.8, INK2, 13)

    rows = [
        ('RIGHT', 'Palm up', 'linear.x +', 'forward', TEAL),
        ('RIGHT', 'Palm down', 'linear.x \u2212', 'backward', ACCENT),
        ('RIGHT', 'Palm right', 'angular.z \u2212', 'turn right', ACCENT),
        ('RIGHT', 'Palm left', 'angular.z +', 'turn left', TEAL),
        ('RIGHT', 'Fist', 'zero', 'base stop', RED),
        ('RIGHT', 'Pinch', 'position 0.8 / 0.0', 'close / open gripper', GOLD),
        ('LEFT', 'raise / lower + index', 'linear.x \u00b1', 'forward / back', BLUE),
        ('LEFT', 'raise / lower + index+middle', 'linear.y \u00b1', 'left / right', BLUE),
        ('LEFT', 'raise / lower + three fingers', 'linear.z \u00b1', 'up / down', BLUE),
        ('LEFT', 'raise / lower + four fingers', 'angular.x \u00b1', 'roll', GOLD),
        ('LEFT', 'raise / lower + all five', 'angular.y \u00b1', 'pitch', GOLD),
        ('LEFT', 'raise / lower + thumb+index', 'angular.z \u00b1', 'yaw', GOLD),
    ]
    top = H - 120
    row_h = 24
    col_x = [M, M + 46, M + 176, M + 330]
    headers = ['HAND', 'GESTURE', 'PUBLISHED FIELD', 'ROBOT']
    round_rect(c, M, top - row_h, CW, row_h, 6, fill=col('#121A24'))
    for i, h in enumerate(headers):
        text(c, col_x[i] + (8 if i else 10), top - 15, h, 'Lato-Bold', 7.2, CARD, tracking=0.6)
    yy = top - row_h
    for i, (hand, gesture, field, robot, color) in enumerate(rows):
        yy -= row_h
        if i % 2 == 0:
            c.setFillColor(col('#FBF8F2'))
            c.rect(M, yy, CW, row_h, stroke=0, fill=1)
        c.setFillColor(color)
        c.rect(M, yy, 3, row_h, stroke=0, fill=1)
        text(c, col_x[0] + 10, yy + 8, hand, 'Lato-Bold', 7.4, color)
        text(c, col_x[1] + 8, yy + 8, gesture, 'Lato', 8, INK)
        text(c, col_x[2] + 8, yy + 8, field, 'Mono', 8, INK2)
        text(c, col_x[3] + 8, yy + 8, robot, 'Lato', 8, INK2)
        c.setStrokeColor(LINE2)
        c.line(M, yy, M + CW, yy)

    c.setStrokeColor(LINE)
    c.line(M, yy - 8, M + CW, yy - 8)

    box_y = 100
    box_h = 290
    gap = 14
    cw = (CW - gap) / 2
    round_rect(c, M, box_y, cw, box_h, 14, fill=col('#121A24'), stroke=None)
    kicker(c, M + 18, box_y + box_h - 22, 'RUN IT', GOLD)
    lines = [
        '$ ./scripts/hand_teleop.sh',
        '',
        '# headless dry run',
        '$ ./scripts/hand_teleop.sh \\',
        '    --ros-args \\',
        '    -p ready_on_start:=false \\',
        '    -p headless:=true',
        '',
        '# preview / calibrate',
        '$ .venv-hand/bin/python \\',
        '    scripts/hand_preview.py',
        '',
        '# keys: C calibrate  R reset  Q quit',
        '',
        '# or via launch (uses the venv python)',
        '$ ros2 launch jackal_gen3lite_teleop \\',
        '    hand_teleop.launch.py',
    ]
    yy = box_y + box_h - 42
    for line in lines:
        color = col('#7ED7C9') if line.startswith('$') else col('#8A98A8')
        text(c, M + 18, yy, line, 'Mono', 7.6, color)
        yy -= 14

    x2 = M + cw + gap
    round_rect(c, x2, box_y, cw, box_h, 14, fill=CARD, stroke=LINE)
    text(c, x2 + 18, box_y + box_h - 22, 'ROS interface', 'Lato-Bold', 11, INK)
    items = [
        ('base', ['/j100_0001/cmd_vel']),
        ('arm', ['/j100_0001/servo_node/', 'delta_twist_cmds']),
        ('frame', ['base_link / arm_0_base_link']),
        ('gripper', ['arm_0_gripper_controller']),
        ('rate', ['25 Hz + watchdog']),
        ('sign', ['height / palm']),
        ('mirror', ['true (image flipped)']),
        ('model', ['data/models/', 'hand_landmarker.task']),
    ]
    yy = box_y + box_h - 46
    for k, parts in items:
        text(c, x2 + 18, yy, k, 'Lato-Bold', 7.6, MUTED)
        for j, part in enumerate(parts):
            text(c, x2 + 92, yy - j * 11, part, 'Mono', 7.2, INK2)
        yy -= 14 + len(parts) * 11

    footer(c)


def build():
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    c = canvas.Canvas(str(OUTPUT), pagesize=(W, H))
    c.setTitle('Hand Gesture Teleoperation — Operator Quick Guide')
    c.setAuthor('Jackal Gen3 Lite project')
    c.setSubject('Signs, axes, gripper and emergency stops')
    for fn in (page_cover, page_basics, page_base, page_arm, page_stop, page_reference):
        fn(c)
        c.showPage()
    c.save()
    print('wrote', OUTPUT)


if __name__ == '__main__':
    build()
