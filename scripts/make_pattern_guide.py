#!/usr/bin/env python3
import sys
from pathlib import Path

from reportlab.pdfbase import pdfmetrics
from reportlab.pdfgen import canvas

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from make_hand_guide import (
    W, H, M, CW, INK, INK2, MUTED, CARD, LINE, LINE2, ACCENT, GOLD, TEAL, BLUE, RED,
    text, para, round_rect, image, chip, kicker, header, footer,
    paper_bg, dark_bg, glow, finger_chips, HANDS, render_hand, S, col,
)

REPO_ROOT = SCRIPT_DIR.parent
OUTPUT = REPO_ROOT / 'docs' / 'hand_teleop_patterns_guide.pdf'


def crop_hand(img):
    return img.crop((int(30 * S), int(30 * S), int(730 * S), int(730 * S)))


def st(thumb=0, index=0, middle=0, ring=0, pinky=0):
    return {
        'thumb': thumb,
        'index': index,
        'middle': middle,
        'ring': ring,
        'pinky': pinky,
    }


ART = dict(HANDS)
ART['fist_pattern'] = crop_hand(render_hand(st(), thumb='fold'))
ART['thumb'] = crop_hand(render_hand(st(), thumb='out'))
ART['index_middle_thumb'] = crop_hand(render_hand(st(index=1, middle=1), thumb='out'))
ART['three_thumb'] = crop_hand(render_hand(st(index=1, middle=1, ring=1), thumb='out'))
ART['pinky'] = crop_hand(render_hand(st(pinky=1), thumb='fold'))
ART['pinky_thumb'] = crop_hand(render_hand(st(thumb=1, pinky=1), thumb='out'))


def pattern_card(c, x, y, w, h, label, sub, art, states, color, title_size=16):
    round_rect(c, x, y, w, h, 14, fill=CARD, stroke=LINE)
    c.setFillColor(color)
    c.rect(x, y + h - 3, w, 3, stroke=0, fill=1)
    size = h - 42
    image(c, art, x + 58, y + h / 2 + 2, size, size)
    text(c, x + 114, y + h - 34, label, 'Lato-Black', title_size, INK)
    text(c, x + 114, y + h - 52, sub, 'Mono-Bold', 8, color)
    finger_chips(c, x + 114, y + 16, states, 14, 3)
    text(c, x + 114 + 84, y + 21, 'fingers', 'Lato', 7, MUTED)


def small_card(c, x, y, w, h, label, sub, art, states, color):
    round_rect(c, x, y, w, h, 14, fill=CARD, stroke=LINE)
    c.setFillColor(color)
    c.rect(x, y + h - 3, w, 3, stroke=0, fill=1)
    image(c, art, x + w / 2, y + h - 52, 66, 66)
    text(c, x + 12, y + 38, label, 'Lato-Black', 11, INK)
    text(c, x + 12, y + 25, sub, 'Lato-Bold', 8, color)
    finger_chips(c, x + 12, y + 8, states, 12, 2.5)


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

    image(c, ART['cover'], W - 172, H - 420, 360, 360)

    kicker(c, M, H - 118, 'OPERATOR QUICK GUIDE  ·  PATTERN MODE', GOLD)
    text(c, M, H - 176, 'Pattern Hand', 'Lato-Black', 45, CARD)
    text(c, M, H - 224, 'Teleoperation', 'Lato-Black', 45, GOLD)
    text(c, M, H - 262, 'Jackal J100  ·  Kinova Gen3 Lite', 'Lato-Bold', 13, col('#9FB0C0'))
    para(c, M, H - 300, 262,
         'A static finger pattern selects each command. The right hand drives the base, '
         'gripper and pitch. The left hand drives the arm axes.', 'Lato', 11.5,
         col('#C6D0DA'), 17)

    items = [
        ('RIGHT HAND', 'Base · gripper · pitch +', TEAL),
        ('LEFT HAND', 'Arm axes · pitch −', BLUE),
        ('NO CALIBRATION', 'show a pattern and go', GOLD),
    ]
    y = H - 420
    for name, sub, color in items:
        c.setFillColor(color)
        c.circle(M + 4, y + 5, 3.2, stroke=0, fill=1)
        text(c, M + 15, y, name, 'Lato-Bold', 8.6, CARD)
        text(c, M + 15, y - 13, sub, 'Lato', 9.6, col('#9FB0C0'))
        y -= 42

    text(c, M, 78, 'Static finger patterns  ·  MediaPipe hand landmarks  ·  25 Hz publish loop',
         'Lato', 8, col('#7C8A99'))
    text(c, M, 58, 'December 2026', 'Lato-Bold', 8, GOLD)


def page_basics(c):
    paper_bg(c)
    header(c, 2, 'No calibration. One pattern, one command.')
    para(c, M, H - 94, CW,
         'Hold one clear finger pattern per hand. The right hand selects a base or gripper '
         'command; the left hand selects one arm axis. Both hands work at the same time.',
         'Lato', 9.8, INK2, 13)

    card_y, card_h = 428, 266
    gap = 14
    cw = (CW - gap) / 2
    cards = [
        ('RIGHT HAND', 'Base + gripper + pitch', TEAL, 'five', [
            'Four finger patterns drive the base',
            'High five opens, fist closes the gripper',
            'Thumb alone raises pitch',
        ]),
        ('LEFT HAND', 'Arm axes + pitch', BLUE, 'four', [
            'Index, middle, ring select X / Y / Z',
            'Four or five fingers select yaw',
            'Pinky selects roll; thumb lowers pitch',
        ]),
    ]
    for i, (title, sub, color, hand_name, bullets) in enumerate(cards):
        x = M + i * (cw + gap)
        round_rect(c, x, card_y, cw, card_h, 16, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, card_y + card_h - 4, cw, 4, stroke=0, fill=1)
        image(c, ART[hand_name], x + cw / 2, card_y + card_h - 104, 112, 112)
        text(c, x + 20, card_y + 82, title, 'Lato-Black', 13, INK)
        text(c, x + 20, card_y + 65, sub, 'Lato-Bold', 9.5, color)
        yy = card_y + 44
        for b in bullets:
            c.setFillColor(color)
            c.circle(x + 23, yy + 3, 1.8, stroke=0, fill=1)
            para(c, x + 30, yy + 5, cw - 48, b, 'Lato', 8.8, INK2, 11)
            yy -= 20

    panel_y, panel_h = 212, 196
    round_rect(c, M, panel_y, CW, panel_h, 16, fill=CARD, stroke=LINE)
    text(c, M + 22, panel_y + panel_h - 30, 'How to hold a pattern', 'Lato-Black', 15, INK)
    steps = [
        'Face the camera with both hands in frame. There is no neutral pose to save.',
        'Extend exactly the fingers in the card, spread them clearly, and hold for two frames.',
        'The HUD shows the detected fingers (T I M R P) and the recognised action.',
        'If a pattern is missed, separate the fingers and hold again. Press R to reset history.',
    ]
    yy = panel_y + panel_h - 55
    for i, s in enumerate(steps):
        c.setFillColor(GOLD)
        c.circle(M + 30, yy + 3.5, 8, stroke=0, fill=1)
        text(c, M + 30, yy, str(i + 1), 'Lato-Black', 9, CARD, 'center')
        para(c, M + 48, yy + 5, CW - 80, s, 'Lato', 9.2, INK2, 12)
        yy -= 34

    panel_y, panel_h = 94, 104
    round_rect(c, M, panel_y, CW, panel_h, 14, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 22, panel_y + panel_h - 24, 'Stop & safety', 'Lato-Bold', 10, INK)
    rules = [
        ('Both hands lost > 0.25 s', 'stop all', RED),
        ('No matching right pattern', 'base zero', MUTED),
        ('No matching left pattern', 'arm zero', MUTED),
        ('No fresh gesture > 0.25 s', 'watchdog zeros', GOLD),
    ]
    col_w = (CW - 44) / 2
    for i, (name, sub, color) in enumerate(rules):
        bx = M + 22 + (i % 2) * col_w
        by = panel_y + 54 if i < 2 else panel_y + 26
        c.setFillColor(color)
        c.circle(bx + 3, by + 3, 2.2, stroke=0, fill=1)
        text(c, bx + 12, by, name, 'Lato-Bold', 8.4, INK)
        text(c, bx + 12, by - 12, sub, 'Lato', 7.8, MUTED)

    tip_y, tip_h = 44, 40
    round_rect(c, M, tip_y, CW, tip_h, 12, fill=col('#121A24'), stroke=None)
    text(c, M + 18, tip_y + 24, 'FINGER KEY', 'Lato-Bold', 7, GOLD, tracking=1.2)
    key = [('T', 'thumb'), ('I', 'index'), ('M', 'middle'), ('R', 'ring'), ('P', 'pinky')]
    cx = M + 96
    for letter, name in key:
        chip(c, cx, tip_y + 12, 15, 15, letter, TEAL, CARD, 7.5, 'Lato-Bold')
        text(c, cx + 20, tip_y + 17, name, 'Lato', 8, col('#C6D0DA'))
        cx += 20 + pdfmetrics.stringWidth(name, 'Lato', 8) + 18
    text(c, W - M - 18, tip_y + 17, 'filled = extended', 'Lato-Italic', 7.6, col('#8A98A8'), 'right')
    footer(c)


def page_right(c):
    paper_bg(c)
    header(c, 3, 'Right hand \u2014 base, gripper, pitch +')
    para(c, M, H - 94, CW,
         'Extend the thumb only for pitch, all five for the gripper, and the index chain for '
         'the base. The number of extended fingers selects the base command.',
         'Lato', 9.8, INK2, 13)

    gap = 13
    cw = (CW - gap) / 2
    card_h = 150
    top = 718
    cards = [
        ('FORWARD', 'linear.x +', ART['index'], st(index=1), GOLD),
        ('BACK', 'linear.x \u2212', ART['index_middle'], st(index=1, middle=1), ACCENT),
        ('TURN RIGHT', 'angular.z \u2212', ART['three'], st(index=1, middle=1, ring=1), ACCENT),
        ('TURN LEFT', 'angular.z +', ART['four'], st(index=1, middle=1, ring=1, pinky=1), TEAL),
    ]
    for i, (label, sub, art, states, color) in enumerate(cards):
        r, ci = divmod(i, 2)
        x = M + ci * (cw + gap)
        y = top - (r + 1) * card_h - r * gap
        pattern_card(c, x, y, cw, card_h, label, sub, art, states, color)

    lower_y = 238
    lower_h = 150
    lgap = 12
    lw = (CW - 2 * lgap) / 3
    lower = [
        ('HIGH FIVE', 'gripper open  ·  0.0', ART['five'], st(1, 1, 1, 1, 1), TEAL),
        ('FIST', 'gripper close  ·  0.8', ART['fist_pattern'], st(), RED),
        ('THUMB', 'pitch +  ·  angular.y +', ART['thumb'], st(thumb=1), GOLD),
    ]
    for i, (label, sub, art, states, color) in enumerate(lower):
        x = M + i * (lw + lgap)
        small_card(c, x, lower_y, lw, lower_h, label, sub, art, states, color)

    round_rect(c, M, 104, CW, 118, 14, fill=col('#FBF8F2'), stroke=LINE2)
    c.setFillColor(RED)
    c.rect(M, 104, 4, 118, stroke=0, fill=1)
    text(c, M + 18, 206, 'The fist is a gripper close, not a stop.', 'Lato-Bold', 10, INK)
    para(c, M + 18, 190, CW - 40,
         'To stop the base, show a non-base pattern or drop the right hand. '
         'Pitch + is the right thumb; the matching pitch \u2212 is the left thumb on page 5.',
         'Lato', 8.6, INK2, 11)
    text(c, M + 18, 128, 'Gripper open 0.0  ·  close 0.8  ·  effort 10.0  ·  25 Hz publish loop',
         'Lato', 8.2, MUTED)
    footer(c)


def page_left_linear(c):
    paper_bg(c)
    header(c, 4, 'Left hand \u2014 linear axes X / Y / Z')
    para(c, M, H - 94, CW,
         'Each axis has a pair: the finger chain increases it, adding the thumb decreases it. '
         'Only one pattern is active at a time.',
         'Lato', 9.8, INK2, 13)

    gap = 13
    cw = (CW - gap) / 2
    card_h = 160
    top = 718
    cards = [
        ('+X', 'linear.x +', ART['index'], st(index=1), TEAL),
        ('\u2212X', 'linear.x \u2212', ART['thumb_index'], st(thumb=1, index=1), ACCENT),
        ('+Y', 'linear.y +', ART['index_middle'], st(index=1, middle=1), TEAL),
        ('\u2212Y', 'linear.y \u2212', ART['index_middle_thumb'], st(thumb=1, index=1, middle=1), ACCENT),
        ('+Z', 'linear.z +', ART['three'], st(index=1, middle=1, ring=1), TEAL),
        ('\u2212Z', 'linear.z \u2212', ART['three_thumb'], st(thumb=1, index=1, middle=1, ring=1), ACCENT),
    ]
    for i, (label, sub, art, states, color) in enumerate(cards):
        r, ci = divmod(i, 2)
        x = M + ci * (cw + gap)
        y = top - (r + 1) * card_h - r * gap
        pattern_card(c, x, y, cw, card_h, label, sub, art, states, color, title_size=18)

    round_rect(c, M, 104, CW, 96, 14, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 22, 184, 'Adding the thumb flips the sign', 'Lato-Bold', 11, INK)
    para(c, M + 22, 168, CW - 44,
         'Index = +X, index + thumb = \u2212X. The same rule gives \u2212Y from +Y and \u2212Z from +Z. '
         'Axes follow ROS REP-103 in arm_0_base_link.', 'Lato', 8.6, INK2, 11)
    text(c, M + 22, 126, 'Thumb  ·  Index  ·  Middle  ·  Ring  ·  Pinky     filled = extended',
         'Lato', 7.6, MUTED)
    footer(c)


def page_left_rotation(c):
    paper_bg(c)
    header(c, 5, 'Left hand \u2014 rotation yaw, roll, pitch')
    para(c, M, H - 94, CW,
         'Yaw uses four or five fingers, roll uses the pinky, and pitch is shared between the '
         'two thumbs. Pitch contributions are summed.',
         'Lato', 9.8, INK2, 13)

    gap = 13
    cw = (CW - gap) / 2
    card_h = 150
    top = 718
    cards = [
        ('+YAW', 'angular.z +', ART['four'], st(index=1, middle=1, ring=1, pinky=1), TEAL),
        ('\u2212YAW', 'angular.z \u2212', ART['five'], st(1, 1, 1, 1, 1), ACCENT),
        ('+ROLL', 'angular.x +', ART['pinky'], st(pinky=1), TEAL),
        ('\u2212ROLL', 'angular.x \u2212', ART['pinky_thumb'], st(thumb=1, pinky=1), ACCENT),
    ]
    for i, (label, sub, art, states, color) in enumerate(cards):
        r, ci = divmod(i, 2)
        x = M + ci * (cw + gap)
        y = top - (r + 1) * card_h - r * gap
        pattern_card(c, x, y, cw, card_h, label, sub, art, states, color, title_size=18)

    strip_y, strip_h = 232, 158
    round_rect(c, M, strip_y, CW, strip_h, 14, fill=col('#121A24'), stroke=None)
    kicker(c, M + 22, strip_y + strip_h - 24, 'PITCH  ·  SHARED BY BOTH THUMBS', GOLD)
    halves = (CW - 44) / 2
    for i, (side, sign, color) in enumerate([
        ('RIGHT THUMB', '+', TEAL), ('LEFT THUMB', '\u2212', ACCENT)
    ]):
        bx = M + 22 + i * halves
        image(c, ART['thumb'], bx + 38, strip_y + 62, 62, 62)
        text(c, bx + 78, strip_y + 78, side, 'Lato-Bold', 8, col('#AEBBC8'))
        text(c, bx + 78, strip_y + 60, 'pitch %s' % sign, 'Lato-Black', 15, color)
        text(c, bx + 78, strip_y + 44, 'angular.y %s' % sign, 'Mono', 7.2, col('#7C8A99'))
    c.setStrokeColor(col('#2A3542'))
    c.line(M + CW / 2, strip_y + 22, M + CW / 2, strip_y + strip_h - 22)
    text(c, M + 22, strip_y + 20, 'Show both thumbs together \u2192 pitch 0', 'Lato-Italic', 7.6, col('#8A98A8'))

    round_rect(c, M, 104, CW, 110, 14, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 22, 190, 'Rotation notes', 'Lato-Bold', 10, INK)
    para(c, M + 22, 174, CW - 44,
         'Yaw + is four fingers (index to pinky); yaw \u2212 is all five. Roll + is pinky alone; '
         'roll \u2212 is pinky + thumb. No matching left pattern \u2192 arm zero.',
         'Lato', 8.6, INK2, 11)
    footer(c)


def page_reference(c):
    paper_bg(c)
    header(c, 6, 'One-page cheat sheet')
    para(c, M, H - 92, CW,
         'Every pattern, with no calibration. T = thumb, I = index, M = middle, R = ring, P = pinky.',
         'Lato', 9.4, INK2, 12)

    rows = [
        ('RIGHT', 'I', 'forward', 'linear.x +', GOLD),
        ('RIGHT', 'I + M', 'backward', 'linear.x \u2212', ACCENT),
        ('RIGHT', 'I + M + R', 'turn right', 'angular.z \u2212', ACCENT),
        ('RIGHT', 'I + M + R + P', 'turn left', 'angular.z +', TEAL),
        ('RIGHT', 'all five', 'gripper open', 'position 0.0', TEAL),
        ('RIGHT', 'fist', 'gripper close', 'position 0.8', RED),
        ('RIGHT', 'T', 'pitch +', 'angular.y +', GOLD),
        ('LEFT', 'I', '+X', 'linear.x +', TEAL),
        ('LEFT', 'I + T', '\u2212X', 'linear.x \u2212', ACCENT),
        ('LEFT', 'I + M', '+Y', 'linear.y +', TEAL),
        ('LEFT', 'I + M + T', '\u2212Y', 'linear.y \u2212', ACCENT),
        ('LEFT', 'I + M + R', '+Z', 'linear.z +', TEAL),
        ('LEFT', 'I + M + R + T', '\u2212Z', 'linear.z \u2212', ACCENT),
        ('LEFT', 'I + M + R + P', '+YAW', 'angular.z +', TEAL),
        ('LEFT', 'all five', '\u2212YAW', 'angular.z \u2212', ACCENT),
        ('LEFT', 'P', '+ROLL', 'angular.x +', TEAL),
        ('LEFT', 'P + T', '\u2212ROLL', 'angular.x \u2212', ACCENT),
        ('LEFT', 'T', 'pitch \u2212', 'angular.y \u2212', GOLD),
    ]

    top = 718
    row_h = 15.4
    col_x = [M, M + 44, M + 150, M + 270]
    headers = ['HAND', 'FINGERS', 'ACTION', 'PUBLISHED FIELD']
    round_rect(c, M, top - 16, CW, 16, 5, fill=col('#121A24'))
    for i, h in enumerate(headers):
        text(c, col_x[i] + (8 if i else 9), top - 11, h, 'Lato-Bold', 6.8, CARD, tracking=0.5)
    yy = top - 16
    for i, (hand, fingers, action, field, color) in enumerate(rows):
        yy -= row_h
        if i % 2 == 0:
            c.setFillColor(col('#FBF8F2'))
            c.rect(M, yy, CW, row_h, stroke=0, fill=1)
        c.setFillColor(color)
        c.rect(M, yy, 2.6, row_h, stroke=0, fill=1)
        hand_color = TEAL if hand == 'RIGHT' else BLUE
        text(c, col_x[0] + 9, yy + 5, hand, 'Lato-Bold', 6.8, hand_color)
        text(c, col_x[1] + 8, yy + 5, fingers, 'Mono', 7.2, INK)
        text(c, col_x[2] + 8, yy + 5, action, 'Lato-Bold', 7.2, INK2)
        text(c, col_x[3] + 8, yy + 5, field, 'Mono', 7.2, color)
        c.setStrokeColor(LINE2)
        c.line(M, yy, M + CW, yy)

    box_y = 104
    box_h = 292
    gap = 14
    cw = (CW - gap) / 2

    round_rect(c, M, box_y, cw, box_h, 14, fill=col('#121A24'), stroke=None)
    kicker(c, M + 18, box_y + box_h - 22, 'RUN IT', GOLD)
    lines = [
        '$ ./scripts/hand_teleop_patterns.sh',
        '',
        '# preview (no calibration)',
        '$ .venv-hand/bin/python \\',
        '    scripts/hand_preview_patterns.py',
        '',
        '# headless dry run',
        '$ ./scripts/hand_teleop_patterns.sh \\',
        '    --ros-args \\',
        '    -p ready_on_start:=false \\',
        '    -p headless:=true',
        '',
        '# keys: R reset   Q quit',
        '',
        '$ ros2 launch jackal_gen3lite_teleop \\',
        '    hand_teleop_patterns.launch.py',
    ]
    yy = box_y + box_h - 42
    for line in lines:
        color = col('#7ED7C9') if line.startswith('$') else col('#8A98A8')
        text(c, M + 18, yy, line, 'Mono', 7.4, color)
        yy -= 14

    x2 = M + cw + gap
    round_rect(c, x2, box_y, cw, box_h, 14, fill=CARD, stroke=LINE)
    text(c, x2 + 18, box_y + box_h - 22, 'ROS interface', 'Lato-Bold', 11, INK)
    items = [
        ('node', ['hand_teleop_patterns']),
        ('base', ['/j100_0001/cmd_vel']),
        ('arm', ['/j100_0001/servo_node/', 'delta_twist_cmds']),
        ('frame', ['base_link / arm_0_base_link']),
        ('gripper', ['arm_0_gripper_controller']),
        ('rate', ['25 Hz + watchdog']),
        ('mirror', ['true']),
        ('model', ['data/models/', 'hand_landmarker.task']),
    ]
    yy = box_y + box_h - 46
    for k, parts in items:
        text(c, x2 + 18, yy, k, 'Lato-Bold', 7.6, MUTED)
        for j, part in enumerate(parts):
            text(c, x2 + 86, yy - j * 11, part, 'Mono', 7.1, INK2)
        yy -= 13 + len(parts) * 11

    footer(c)


def build():
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    c = canvas.Canvas(str(OUTPUT), pagesize=(W, H))
    c.setTitle('Pattern Hand Teleoperation — Operator Quick Guide')
    c.setAuthor('Jackal Gen3 Lite project')
    c.setSubject('Static finger patterns, no calibration')
    for fn in (page_cover, page_basics, page_right, page_left_linear, page_left_rotation, page_reference):
        fn(c)
        c.showPage()
    c.save()
    print('wrote', OUTPUT)


if __name__ == '__main__':
    build()
