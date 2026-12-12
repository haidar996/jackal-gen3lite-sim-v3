#!/usr/bin/env python3
import math
import re
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from reportlab.pdfgen import canvas

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from make_hand_guide import (
    INK, INK2, MUTED, PAPER, CARD, LINE, LINE2, ACCENT, GOLD, TEAL, BLUE, RED,
    text, para, round_rect, image, chip, kicker, finger_chips, col,
    render_hand, S,
)
from make_pattern_guide import ART

REPO_ROOT = SCRIPT_DIR.parent
DOCS = REPO_ROOT / 'docs'
OUTPUT = DOCS / 'Week4_Hand_Teleoperation.pdf'
TMP = Path('/tmp/opencode/week4_deck')
TMP.mkdir(parents=True, exist_ok=True)

DW, DH = 960, 540
M = 44
CW = DW - 2 * M
BODY_FONT = 'Lato'
HEAD_FONT = 'Lato-Black'
BOLD = 'Lato-Bold'
MONO = 'Mono'

REPO_URL = 'https://github.com/haidar996/jackal-gen3lite-sim-v3'
VIDEO_BASE = REPO_URL + '/blob/main/docs/week4_base_gripper.mp4'
VIDEO_ARM = REPO_URL + '/blob/main/docs/week4_arm.mp4'
GUIDE_JOY = REPO_URL + '/blob/main/docs/hand_teleop_guide.pdf'
GUIDE_PAT = REPO_URL + '/blob/main/docs/hand_teleop_patterns_guide.pdf'
PICS_URL = REPO_URL + '/tree/main/docs/pics'


def crop_hand(img):
    return img.crop((int(30 * S), int(30 * S), int(730 * S), int(730 * S)))


LANDMARK_HAND = crop_hand(render_hand(
    {'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1},
    thumb='out',
    landmarks=True,
))

FONT_SMALL = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 12)
FONT_MED = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 14)


def run(cmd):
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def make_storyboard(mp4, times, name):
    frames = []
    for i, t in enumerate(times):
        frame_path = TMP / ('%s_%02d.png' % (name, i))
        run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', str(t), '-i', str(mp4),
             '-frames:v', '1', str(frame_path)])
        frames.append(Image.open(frame_path).convert('RGB'))
    cell_w, cell_h = 258, 145
    gap, label_h = 8, 15
    cols, rows = 3, 2
    sheet = Image.new('RGB', (cols * cell_w + (cols - 1) * gap,
                              rows * (cell_h + label_h) + (rows - 1) * gap), (255, 255, 255))
    draw = ImageDraw.Draw(sheet)
    for i, (frame, t) in enumerate(zip(frames, times)):
        r, c = divmod(i, cols)
        frame = frame.resize((cell_w, cell_h), Image.LANCZOS)
        x = c * (cell_w + gap)
        y = r * (cell_h + label_h + gap)
        sheet.paste(frame, (x, y))
        draw.text((x + 4, y + cell_h + 1), 't = %ds' % t, font=FONT_SMALL, fill=(40, 40, 40))
    return sheet


def make_gallery(paths, cols, cell_w, cell_h, label_h, gap, name):
    rows = math.ceil(len(paths) / cols)
    sheet = Image.new('RGB', (cols * cell_w + (cols - 1) * gap,
                              rows * (cell_h + label_h) + (rows - 1) * gap), (246, 243, 238))
    draw = ImageDraw.Draw(sheet)
    for i, path in enumerate(paths):
        r, c = divmod(i, cols)
        img = Image.open(path).convert('RGB')
        img.thumbnail((cell_w, cell_h), Image.LANCZOS)
        x = c * (cell_w + gap) + (cell_w - img.width) // 2
        y = r * (cell_h + label_h + gap)
        sheet.paste(img, (x, y))
        stamp = path.stem.split()[-1]
        draw.text((c * (cell_w + gap) + 3, y + cell_h + 1),
                  stamp, font=FONT_SMALL, fill=(70, 70, 70))
    return sheet


def make_guide_cover(pdf, name):
    prefix = TMP / name
    run(['pdftoppm', '-f', '1', '-l', '1', '-r', '110', '-png', '-singlefile',
         str(pdf), str(prefix)])
    return Image.open(str(prefix) + '.png').convert('RGB')


def add_link(c, url, x, y, w, h):
    c.linkURL(url, (x, y, x + w, y + h), relative=0)


def light_bg(c):
    c.setFillColor(PAPER)
    c.rect(0, 0, DW, DH, stroke=0, fill=1)


def dark_bg(c):
    steps = 90
    for i in range(steps):
        t = i / (steps - 1)
        c.setFillColor(col('#0C1118') if t < 0.5 else col('#131C27'))
        r = 12 + (23 - 12) * t
        g = 17 + (32 - 17) * t
        b = 24 + (44 - 24) * t
        c.setFillColorRGB(r / 255, g / 255, b / 255)
        c.rect(0, DH * i / steps, DW, DH / steps + 1, stroke=0, fill=1)


def header(c, number, section, title, subtitle=None):
    kicker(c, M, DH - 24, 'WEEK 4  ·  HAND-GESTURE TELEOPERATION', MUTED)
    text(c, DW - M, DH - 24, '%02d' % number, BOLD, 8, MUTED, 'right')
    c.setStrokeColor(LINE)
    c.setLineWidth(0.7)
    c.line(M, DH - 34, DW - M, DH - 34)
    text(c, M, DH - 64, title, HEAD_FONT, 24, INK)
    if subtitle:
        text(c, M, DH - 84, subtitle, BODY_FONT, 9.5, INK2)
    text(c, DW - M, DH - 64, section.upper(), BOLD, 7.6, ACCENT, 'right', tracking=1.4)


def footer(c, dark=False):
    color = col('#5C6A7A') if dark else MUTED
    c.setStrokeColor(col('#2A3542') if dark else LINE)
    c.setLineWidth(0.6)
    c.line(M, 28, DW - M, 28)
    text(c, M, 16, 'Week 4  ·  Hand-gesture teleoperation', BODY_FONT, 7, color)
    text(c, DW - M, 16, 'github.com/haidar996/jackal-gen3lite-sim-v3', MONO, 7, color, 'right')


def stat_tile(c, x, y, w, h, value, label, color):
    round_rect(c, x, y, w, h, 12, fill=CARD, stroke=LINE)
    c.setFillColor(color)
    c.rect(x, y + h - 3, w, 3, stroke=0, fill=1)
    text(c, x + 16, y + h - 34, value, HEAD_FONT, 24, INK)
    text(c, x + 16, y + 14, label, BODY_FONT, 8.2, MUTED)


def gesture_card(c, x, y, w, h, label, field, art, states, color, image_size=78, label_size=12):
    round_rect(c, x, y, w, h, 12, fill=CARD, stroke=LINE)
    c.setFillColor(color)
    c.rect(x, y + h - 3, w, 3, stroke=0, fill=1)
    image(c, art, x + image_size / 2 + 8, y + h / 2 + 2, image_size, image_size)
    tx = x + image_size + 22
    text(c, tx, y + h - 26, label, HEAD_FONT, label_size, INK)
    text(c, tx, y + h - 42, field, MONO, 7.2, color)
    finger_chips(c, tx, y + 12, states, 12, 2.5)


def arrow(c, x1, y1, x2, y2, color=ACCENT, width=2.0, head=7):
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


def bullet(c, x, y, width, title, body, color=TEAL, title_size=11, body_size=8.8):
    c.setFillColor(color)
    c.circle(x + 3, y + 4, 2.6, stroke=0, fill=1)
    text(c, x + 12, y, title, BOLD, title_size, INK)
    if body:
        para(c, x + 12, y - 15, width - 16, body, BODY_FONT, body_size, INK2, 11.5)


def code_panel(c, x, y, w, h, lines, title, accent=GOLD, size=7.6):
    round_rect(c, x, y, w, h, 12, fill=col('#121A24'), stroke=None)
    kicker(c, x + 16, y + h - 20, title, accent)
    yy = y + h - 40
    for line in lines:
        color = col('#7ED7C9') if line.startswith('$') else col('#8A98A8')
        text(c, x + 16, yy, line, MONO, size, color)
        yy -= size + 5.2


def slide_title(c):
    dark_bg(c)
    c.setStrokeColor(col('#27313D'))
    c.setLineWidth(0.5)
    for gx in range(0, DW + 1, 40):
        c.line(gx, 0, gx, DH)
    for gy in range(0, DH + 1, 40):
        c.line(0, gy, DW, gy)
    c.setStrokeColor(col('#3A4656'))
    c.setLineWidth(0.7)
    for r in (110, 165, 220):
        c.circle(DW - 190, DH - 250, r, stroke=1, fill=0)
    image(c, ART['cover'], DW - 190, DH - 260, 330, 330)

    kicker(c, M, DH - 90, 'OPERATOR QUICK GUIDE  ·  PATTERN MODE', GOLD)
    text(c, M, DH - 150, 'Teaching the robot', HEAD_FONT, 40, CARD)
    text(c, M, DH - 194, 'to read hands', HEAD_FONT, 40, GOLD)
    text(c, M, DH - 228, 'Vision, software and ROS for camera-space teleoperation',
         BOLD, 12, col('#9FB0C0'))
    para(c, M, DH - 262, 360,
         'A webcam frame becomes 21 landmarks, then a hand pattern, then base, arm and gripper '
         'commands. Two mappings: joystick and no-calibration pattern mode.',
         BODY_FONT, 10.5, col('#C6D0DA'), 15.5)

    for i, (value, label) in enumerate([('21', 'landmarks'), ('2', 'hands'), ('25 Hz', 'publish'), ('2', 'modes')]):
        x = M + i * 92
        text(c, x, 96, value, HEAD_FONT, 20, GOLD)
        text(c, x, 80, label, BODY_FONT, 8, col('#9FB0C0'))

    text(c, M, 48, 'Jackal J100  ·  Kinova Gen3 lite  ·  ROS 2 Jazzy  ·  Gazebo Harmonic',
         BODY_FONT, 8, col('#7C8A99'))
    text(c, DW - M, 48, 'December 2026', BOLD, 8, GOLD, 'right')


def slide_objectives(c):
    light_bg(c)
    header(c, 2, 'OVERVIEW', 'What this week is about')
    items = [
        ('01  VISION', 'Detect two hands and turn 21 landmarks into five reliable finger states.', TEAL),
        ('02  SOFTWARE', 'Classify gestures into commands, draw a HUD, and fail safely.', BLUE),
        ('03  ROS', 'Publish base and arm velocities, drive the gripper, keep a watchdog.', GOLD),
    ]
    y = 350
    for title, body, color in items:
        c.setFillColor(color)
        c.circle(M + 14, y + 12, 13, stroke=0, fill=1)
        text(c, M + 14, y + 8, title.split()[0], HEAD_FONT, 9, CARD, 'center')
        text(c, M + 38, y + 12, title.split('  ')[1], HEAD_FONT, 16, INK)
        para(c, M + 38, y, 470, body, BODY_FONT, 10, INK2, 14)
        y -= 82

    tiles = [
        ('21', 'landmarks per hand', TEAL),
        ('2', 'hands at once', BLUE),
        ('~18 ms', 'inference / frame', ACCENT),
        ('25 Hz', 'publish loop', GOLD),
    ]
    for i, (value, label, color) in enumerate(tiles):
        x = M + 520 + (i % 2) * 100
        yy = 330 - (i // 2) * 92
        stat_tile(c, x, yy, 92, 76, value, label, color)

    round_rect(c, M, 70, CW, 48, 12, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 18, 92, 'Output', BOLD, 9, INK)
    text(c, M + 80, 92, 'two TwistStamped topics  +  one gripper action  +  one arm-ready action',
         MONO, 7.8, INK2)
    footer(c)


def slide_architecture(c):
    light_bg(c)
    header(c, 3, 'ARCHITECTURE', 'From one camera frame to three robot surfaces',
           'Vision produces observations; software turns them into commands; ROS publishes them.')
    boxes = [
        ('CAMERA', '640 × 480', 'mirrored', TEAL, 'VISION'),
        ('MEDIAPIPE', '21 landmarks', '2 hands', TEAL, 'VISION'),
        ('CLASSIFIER', '5-bit pattern', 'to command', BLUE, 'SOFTWARE'),
        ('ROS 2 NODE', '25 Hz loop', 'watchdog', GOLD, 'ROS'),
        ('ROBOT', 'base · arm', 'gripper', GOLD, 'ROS'),
    ]
    gap = 18
    bw = (CW - 4 * gap) / 5
    y = 270
    for i, (name, l1, l2, color, layer) in enumerate(boxes):
        x = M + i * (bw + gap)
        round_rect(c, x, y, bw, 105, 12, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, y + 102, bw, 3, stroke=0, fill=1)
        text(c, x + 12, y + 82, name, HEAD_FONT, 11, INK)
        text(c, x + 12, y + 64, l1, MONO, 7.4, color)
        text(c, x + 12, y + 50, l2, MONO, 7.4, MUTED)
        kicker(c, x + 12, y + 12, layer, color)
        if i < 4:
            ax = x + bw + 3
            arrow(c, ax, y + 52, ax + gap - 6, y + 52, ACCENT, 1.6, 6)

    text(c, M, 225, 'Layer responsibilities', BOLD, 9, INK)
    bands = [
        ('VISION', 'camera + MediaPipe landmarks', TEAL, M, 300),
        ('SOFTWARE', 'finger logic + command mapping + HUD', BLUE, M + 306, 300),
        ('ROS', 'topics, actions, watchdog, robot', GOLD, M + 612, 260),
    ]
    for label, body, color, x, w in bands:
        round_rect(c, x, 130, w, 72, 10, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, 130, 4, 72, stroke=0, fill=1)
        text(c, x + 14, 180, label, HEAD_FONT, 10, color)
        para(c, x + 14, 164, w - 24, body, BODY_FONT, 8.4, INK2, 11)

    round_rect(c, M, 62, CW, 48, 10, fill=col('#121A24'), stroke=None)
    text(c, M + 16, 84, 'Data contract:', BOLD, 8, GOLD)
    text(c, M + 96, 84, 'frame  →  HandObservation  →  PatternCommand  →  TwistStamped + gripper goal',
         MONO, 7.4, col('#C6D0DA'))
    footer(c)


def slide_vision_landmarks(c):
    light_bg(c)
    header(c, 4, 'VISION', 'Vision work — pixels to 21 landmarks',
           'MediaPipe HandLandmarker runs on every frame and returns one observation per hand.')
    bullets = [
        ('Tasks API, VIDEO mode', 'HandLandmarker with a 7.9 MB .task model, two hands, confidence 0.5.'),
        ('Normalised + world landmarks', '21 image-normalised points and 21 metric world points per hand.'),
        ('Handedness and score', 'Each observation carries Left/Right and a confidence used for filtering.'),
        ('Mirrored input', 'The frame is flipped before inference so the operator sees a mirror view.'),
        ('Cost', 'About 18 ms per frame; the webcam at 7–12 FPS is the real bottleneck.'),
    ]
    y = 405
    for title, body in bullets:
        bullet(c, M, y, 480, title, body, TEAL, 9.5, 8.4)
        y -= 58

    image(c, LANDMARK_HAND, DW - 210, 250, 270, 270)
    text(c, DW - 210, 100, '21 landmarks per hand', BOLD, 9, INK, 'center')
    text(c, DW - 210, 86, 'wrist · MCP · PIP · DIP · tip', MONO, 7, MUTED, 'center')
    footer(c)


def slide_vision_fingers(c):
    light_bg(c)
    header(c, 5, 'VISION', 'Vision work — landmarks to finger states',
           'Each hand becomes a 5-bit pattern over thumb, index, middle, ring and pinky.')
    text(c, M, 402, 'Extension test', BOLD, 11, INK)
    para(c, M, 386, 390,
         'A finger is extended when the angle at the PIP joint is large and the tip is farther '
         'from the wrist than the PIP. The thumb uses a tighter angle plus spread from the index MCP.',
         BODY_FONT, 9, INK2, 13)
    text(c, M, 330, 'Patterns used by the robot', BOLD, 11, INK)
    text(c, M, 314, 'T  thumb  ·  I  index  ·  M  middle  ·  R  ring  ·  P  pinky      filled = extended',
         BODY_FONT, 8, MUTED)

    cards = [
        ('index', ART['index'], {'thumb': 0, 'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}),
        ('index + middle', ART['index_middle'],
         {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 0, 'pinky': 0}),
        ('three', ART['three'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 0}),
        ('four', ART['four'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}),
        ('five', ART['five'], {'thumb': 1, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}),
    ]
    gap = 10
    bw = (CW - 4 * gap) / 5
    for i, (name, art, states) in enumerate(cards):
        x = M + i * (bw + gap)
        round_rect(c, x, 160, bw, 130, 12, fill=CARD, stroke=LINE)
        image(c, art, x + bw / 2, 246, 84, 84)
        text(c, x + bw / 2, 186, name, BOLD, 8.5, INK, 'center')
        finger_chips(c, x + 16, 166, states, 12, 2.5)

    round_rect(c, M, 70, CW, 62, 10, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 16, 108, 'Why exact patterns', BOLD, 9, INK)
    text(c, M + 16, 90, 'The pattern mode matches the full 5-bit set, so a command is either a clean hit or no command.',
         BODY_FONT, 8.4, INK2)
    footer(c)


def slide_software(c):
    light_bg(c)
    header(c, 6, 'SOFTWARE', 'Software work — two classifiers, one command model',
           'Both modes produce the same command object, so the ROS layer is shared.')
    gap = 16
    cw = (CW - gap) / 2

    round_rect(c, M, 190, cw, 220, 14, fill=CARD, stroke=LINE)
    c.setFillColor(TEAL)
    c.rect(M, 407, cw, 3, stroke=0, fill=1)
    text(c, M + 18, 380, 'Joystick mode', HEAD_FONT, 15, INK)
    text(c, M + 18, 364, 'hand_gestures.py', MONO, 7.6, TEAL)
    items = [
        'Right palm centre is a 2D joystick around a calibrated neutral.',
        'Deadzone 4 %, full scale at 20 % of the frame.',
        'Right pinch opens and closes the gripper with hysteresis.',
        'Left height picks the sign; finger pattern picks the arm axis.',
        'Press C to capture the neutral pose.',
    ]
    y = 340
    for item in items:
        c.setFillColor(TEAL)
        c.circle(M + 22, y + 3, 1.8, stroke=0, fill=1)
        para(c, M + 30, y + 5, cw - 48, item, BODY_FONT, 8.5, INK2, 11)
        y -= 30

    x2 = M + cw + gap
    round_rect(c, x2, 190, cw, 220, 14, fill=CARD, stroke=LINE)
    c.setFillColor(BLUE)
    c.rect(x2, 407, cw, 3, stroke=0, fill=1)
    text(c, x2 + 18, 380, 'Pattern mode', HEAD_FONT, 15, INK)
    text(c, x2 + 18, 364, 'hand_patterns.py', MONO, 7.6, BLUE)
    items = [
        'Exact 5-bit patterns select base, arm and gripper commands.',
        'Two agreeing frames confirm a pattern; no calibration.',
        'Right hand: base, gripper, pitch +.',
        'Left hand: X / Y / Z, yaw, roll, pitch −.',
        'R resets the history; the HUD shows the detected fingers.',
    ]
    y = 340
    for item in items:
        c.setFillColor(BLUE)
        c.circle(x2 + 22, y + 3, 1.8, stroke=0, fill=1)
        para(c, x2 + 30, y + 5, cw - 48, item, BODY_FONT, 8.5, INK2, 11)
        y -= 30

    modules = ['hand_backend', 'hand_gestures', 'hand_patterns', 'hand_overlay', 'nodes']
    x = M
    for name in modules:
        w = 26 + len(name) * 5.2
        chip(c, x, 140, w, 20, name, col('#121A24'), CARD, 7.4, MONO)
        x += w + 8
    text(c, M, 112, 'Shared backend  ·  shared HUD helpers  ·  separate classifiers', BODY_FONT, 8, MUTED)
    text(c, M, 92, 'The command object is the contract between gesture logic and ROS.',
         BODY_FONT, 8.4, INK2)
    footer(c)


def slide_ros(c):
    light_bg(c)
    header(c, 7, 'ROS', 'ROS work — nodes, topics, actions',
           'One node owns the loop; the robot is driven through standard ROS interfaces.')
    round_rect(c, M, 110, 360, 300, 14, fill=col('#121A24'), stroke=None)
    kicker(c, M + 18, 388, 'NODE', GOLD)
    text(c, M + 18, 364, 'hand_teleop_patterns', HEAD_FONT, 14, CARD)
    text(c, M + 18, 346, 'or hand_teleop', MONO, 7.4, col('#8A98A8'))
    lines = [
        ('capture thread', 'camera + MediaPipe'),
        ('classifier', 'pattern or joystick'),
        ('publish loop', '25 Hz'),
        ('watchdog', 'zeros when stale'),
        ('ready pose', 'Servo pause + trajectory'),
    ]
    y = 312
    for name, body in lines:
        c.setFillColor(TEAL)
        c.circle(M + 24, y + 3, 2, stroke=0, fill=1)
        text(c, M + 34, y, name, BOLD, 8.6, CARD)
        text(c, M + 34, y - 12, body, BODY_FONT, 7.8, col('#8A98A8'))
        y -= 34

    x2 = M + 380
    rows = [
        ('publish', '/j100_0001/cmd_vel', 'TwistStamped'),
        ('publish', '/j100_0001/servo_node/delta_twist_cmds', 'TwistStamped'),
        ('action', '/j100_0001/arm_0_gripper_controller/gripper_cmd', 'GripperCommand'),
        ('action', '/j100_0001/arm_0_joint_trajectory_controller/...', 'FollowJointTrajectory'),
        ('service', 'servo pause / switch_command_type', 'SetBool / ServoCommandType'),
        ('frame', 'base_link · arm_0_base_link', 'TF'),
    ]
    y = 390
    for kind, name, typ in rows:
        color = {'publish': TEAL, 'action': BLUE, 'service': GOLD, 'frame': MUTED}[kind]
        round_rect(c, x2, y - 18, 80, 20, 10, fill=color, stroke=None)
        text(c, x2 + 40, y - 12, kind.upper(), BOLD, 6.6, CARD, 'center')
        text(c, x2 + 92, y - 8, name, MONO, 7.4, INK)
        text(c, x2 + 92, y - 21, typ, MONO, 6.6, MUTED)
        y -= 44

    round_rect(c, M, 62, CW, 32, 8, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 14, 74, 'Servo is switched to TWIST before base/arm commands; the arm starts in a ready pose to avoid the singular straight-up configuration.',
         BODY_FONT, 7.6, INK2)
    footer(c)


def slide_modes(c):
    light_bg(c)
    header(c, 8, 'COMPARISON', 'Two ways to drive the robot',
           'Same perception, same ROS interfaces, different operator experience.')
    gap = 16
    cw = (CW - gap) / 2
    cards = [
        ('JOYSTICK MODE', 'hand_teleop.py', 'C calibration', ART['neutral'], TEAL, [
            'Palm joystick drives the base',
            'Pinch drives the gripper',
            'Left height + pattern drives the arm',
        ]),
        ('PATTERN MODE', 'hand_teleop_patterns.py', 'no calibration', ART['four'], BLUE, [
            'Index chain drives the base',
            'High five / fist drives the gripper',
            'Exact patterns drive each arm axis',
        ]),
    ]
    for i, (name, file, tag, art, color, items) in enumerate(cards):
        x = M + i * (cw + gap)
        round_rect(c, x, 240, cw, 170, 14, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, 407, cw, 3, stroke=0, fill=1)
        image(c, art, x + 70, 330, 100, 100)
        text(c, x + 140, 370, name, HEAD_FONT, 14, INK)
        text(c, x + 140, 354, file, MONO, 7.2, color)
        chip(c, x + 140, 330, 26 + len(tag) * 5.4, 18, tag, color, CARD, 7, BOLD)
        yy = 300
        for item in items:
            c.setFillColor(color)
            c.circle(x + 146, yy + 3, 1.8, stroke=0, fill=1)
            text(c, x + 154, yy, item, BODY_FONT, 8.2, INK2)
            yy -= 18

    rows = [
        ('Calibration', 'press C', 'none'),
        ('Base input', 'palm position joystick', 'four finger patterns'),
        ('Arm input', 'height + finger pattern', 'exact finger patterns'),
        ('Gripper', 'thumb-index pinch', 'high five / fist'),
        ('Best for', 'fine continuous control', 'teaching and clear demos'),
    ]
    y = 200
    col_x = [M, M + 150, M + 400]
    for j, head in enumerate(['', 'JOYSTICK', 'PATTERN']):
        text(c, col_x[j] + (0 if j else 4), y + 8, head, BOLD, 7.4, MUTED, tracking=0.6)
    y -= 10
    for label, joy, pat in rows:
        y -= 20
        text(c, col_x[0], y, label, BOLD, 8.2, INK)
        text(c, col_x[1], y, joy, BODY_FONT, 8.2, INK2)
        text(c, col_x[2], y, pat, BODY_FONT, 8.2, INK2)
        c.setStrokeColor(LINE2)
        c.line(M, y - 5, M + CW, y - 5)
    footer(c)


def slide_right_hand(c):
    light_bg(c)
    header(c, 9, 'MAPPING', 'Right hand — base, gripper and pitch',
           'The number of extended fingers selects a base command; the thumb and full hand are special.')
    top = [
        ('FORWARD', 'linear.x +', ART['index'], {'thumb': 0, 'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}, GOLD),
        ('BACK', 'linear.x -', ART['index_middle'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 0, 'pinky': 0}, ACCENT),
        ('TURN RIGHT', 'angular.z -', ART['three'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 0}, ACCENT),
        ('TURN LEFT', 'angular.z +', ART['four'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, TEAL),
    ]
    gap = 10
    bw = (CW - 3 * gap) / 4
    for i, (label, field, art, states, color) in enumerate(top):
        x = M + i * (bw + gap)
        gesture_card(c, x, 255, bw, 150, label, field, art, states, color, 74, 11)

    lower = [
        ('HIGH FIVE', 'gripper open', ART['five'], {'thumb': 1, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, TEAL),
        ('FIST', 'gripper close', ART['fist_pattern'], {'thumb': 0, 'index': 0, 'middle': 0, 'ring': 0, 'pinky': 0}, RED),
        ('THUMB', 'pitch +', ART['thumb'], {'thumb': 1, 'index': 0, 'middle': 0, 'ring': 0, 'pinky': 0}, GOLD),
    ]
    bw2 = (CW - 2 * 12) / 3
    for i, (label, field, art, states, color) in enumerate(lower):
        x = M + i * (bw2 + 12)
        gesture_card(c, x, 90, bw2, 145, label, field, art, states, color, 84, 13)

    text(c, M, 72, 'No matching right pattern -> base zero.  A fist closes the gripper; it is not a stop.',
         BODY_FONT, 8, MUTED)
    footer(c)


def slide_left_linear(c):
    light_bg(c)
    header(c, 10, 'MAPPING', 'Left hand — linear axes X / Y / Z',
           'Each axis has a pair: the finger chain increases it, adding the thumb decreases it.')
    cards = [
        ('+X', 'linear.x +', ART['index'], {'thumb': 0, 'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}, TEAL),
        ('-X', 'linear.x -', ART['thumb_index'], {'thumb': 1, 'index': 1, 'middle': 0, 'ring': 0, 'pinky': 0}, ACCENT),
        ('+Y', 'linear.y +', ART['index_middle'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 0, 'pinky': 0}, TEAL),
        ('-Y', 'linear.y -', ART['index_middle_thumb'], {'thumb': 1, 'index': 1, 'middle': 1, 'ring': 0, 'pinky': 0}, ACCENT),
        ('+Z', 'linear.z +', ART['three'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 0}, TEAL),
        ('-Z', 'linear.z -', ART['three_thumb'], {'thumb': 1, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 0}, ACCENT),
    ]
    gap = 12
    cw = (CW - gap) / 2
    for i, (label, field, art, states, color) in enumerate(cards):
        r, ci = divmod(i, 2)
        x = M + ci * (cw + gap)
        y = 320 - r * 105
        round_rect(c, x, y, cw, 95, 12, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, y + 92, cw, 3, stroke=0, fill=1)
        image(c, art, x + 56, y + 48, 74, 74)
        text(c, x + 112, y + 64, label, HEAD_FONT, 20, INK)
        text(c, x + 112, y + 46, field, MONO, 8, color)
        finger_chips(c, x + 112, y + 16, states, 12, 2.5)

    round_rect(c, M, 54, CW, 50, 10, fill=col('#FBF8F2'), stroke=LINE2)
    text(c, M + 16, 88, 'Adding the thumb flips the sign', BOLD, 9, INK)
    text(c, M + 16, 72, 'Index = +X, index + thumb = -X; the same rule gives -Y from +Y and -Z from +Z. Axes follow ROS REP-103 in arm_0_base_link.',
         BODY_FONT, 8.2, INK2)
    footer(c)


def slide_left_rotation(c):
    light_bg(c)
    header(c, 11, 'MAPPING', 'Left hand — yaw, roll and shared pitch',
           'Rotations use four or five fingers and the pinky; pitch is shared by both thumbs.')
    cards = [
        ('+YAW', 'angular.z +', ART['four'], {'thumb': 0, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, TEAL),
        ('-YAW', 'angular.z -', ART['five'], {'thumb': 1, 'index': 1, 'middle': 1, 'ring': 1, 'pinky': 1}, ACCENT),
        ('+ROLL', 'angular.x +', ART['pinky'], {'thumb': 0, 'index': 0, 'middle': 0, 'ring': 0, 'pinky': 1}, TEAL),
        ('-ROLL', 'angular.x -', ART['pinky_thumb'], {'thumb': 1, 'index': 0, 'middle': 0, 'ring': 0, 'pinky': 1}, ACCENT),
    ]
    gap = 12
    cw = (CW - gap) / 2
    for i, (label, field, art, states, color) in enumerate(cards):
        r, ci = divmod(i, 2)
        x = M + ci * (cw + gap)
        y = 310 - r * 115
        round_rect(c, x, y, cw, 105, 12, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.rect(x, y + 102, cw, 3, stroke=0, fill=1)
        image(c, art, x + 56, y + 52, 82, 82)
        text(c, x + 112, y + 72, label, HEAD_FONT, 20, INK)
        text(c, x + 112, y + 54, field, MONO, 8, color)
        finger_chips(c, x + 112, y + 22, states, 12, 2.5)

    round_rect(c, M, 72, CW, 100, 12, fill=col('#121A24'), stroke=None)
    kicker(c, M + 16, 150, 'PITCH  ·  SHARED BY BOTH THUMBS', GOLD)
    image(c, ART['thumb'], M + 54, 108, 56, 56)
    text(c, M + 92, 122, 'RIGHT THUMB', BOLD, 7.4, col('#AEBBC8'))
    text(c, M + 92, 106, 'pitch +', HEAD_FONT, 14, TEAL)
    text(c, M + 200, 116, 'angular.y +', MONO, 7.2, col('#7C8A99'))

    image(c, ART['thumb'], M + 360, 108, 56, 56)
    text(c, M + 398, 122, 'LEFT THUMB', BOLD, 7.4, col('#AEBBC8'))
    text(c, M + 398, 106, 'pitch -', HEAD_FONT, 14, ACCENT)
    text(c, M + 506, 116, 'angular.y -', MONO, 7.2, col('#7C8A99'))

    text(c, M + 650, 116, 'both thumbs -> 0', BODY_FONT, 8, col('#C6D0DA'))
    footer(c)


def slide_safety(c):
    light_bg(c)
    header(c, 12, 'SAFETY', 'Safety and reliability',
           'Every failure path ends in a deterministic stop or a zero command.')
    bullets = [
        ('Two-frame confirmation', 'A pattern must agree for two frames before it is used.'),
        ('Lost-hand timeout', 'Both hands gone for 0.25 s -> stop all.'),
        ('Watchdog', 'No fresh command for 0.25 s -> base and arm zeros.'),
        ('Gripper transitions', 'Open/close is sent only when the pattern changes.'),
        ('Operator keys', 'R resets history; Q publishes zeros and quits.'),
    ]
    y = 400
    for title, body in bullets:
        bullet(c, M, y, 470, title, body, RED if 'stop' in body or 'zeros' in body else GOLD, 9.5, 8.4)
        y -= 48

    image(c, Image.open(DOCS / 'pics' / 'Screenshot from 2026-12-12 19-42-07.png').convert('RGB'),
          DW - 190, 290, 300, 170)
    text(c, DW - 190, 196, 'Live HUD with hand landmarks', BOLD, 8, INK, 'center')

    stages = [
        ('0.00 s', 'gesture lost', 'last command held', TEAL),
        ('0.15 s', 'both hands gone', 'stop all', ACCENT),
        ('0.25 s', 'no fresh command', 'base + arm zeros', RED),
        ('always', 'watchdog', '25 Hz safety', GOLD),
    ]
    bw = (CW - 32) / 4
    for i, (t, title, sub, color) in enumerate(stages):
        x = M + i * bw
        round_rect(c, x, 58, bw - 8, 92, 10, fill=CARD, stroke=LINE)
        c.setFillColor(color)
        c.circle(x + 16, 136, 4, stroke=0, fill=1)
        text(c, x + 14, 118, t, MONO, 7.2, MUTED)
        text(c, x + 14, 100, title, BOLD, 8.4, INK)
        text(c, x + 14, 84, sub, BODY_FONT, 7.6, INK2)
        if i < 3:
            c.setStrokeColor(LINE)
            c.line(x + bw - 8, 108, x + bw, 108)
    footer(c)


def slide_video(c, number, title, subtitle, storyboard, url, caption):
    light_bg(c)
    header(c, number, 'DEMO', title, subtitle)
    w, h = 800, 333
    x = (DW - w) / 2
    y = 82
    image(c, storyboard, DW / 2, y + h / 2, w, h)
    add_link(c, url, x, y, w, h)
    chip(c, DW - M - 132, DH - 96, 132, 20, 'WATCH ON GITHUB', ACCENT, CARD, 7, BOLD)
    add_link(c, url, DW - M - 132, DH - 96, 132, 20)
    text(c, M, 62, caption, BODY_FONT, 8, INK2)
    text(c, DW - M, 62, 'click the storyboard to open the video', BODY_FONT, 7.4, MUTED, 'right')
    footer(c)


def slide_gallery(c, number, title, subtitle, sheet, top_text):
    light_bg(c)
    header(c, number, 'SCREENSHOTS', title, subtitle)
    w = 780
    h = w * sheet.height / sheet.width
    x = (DW - w) / 2
    y = 64 + max(0, (375 - h) / 2)
    image(c, sheet, DW / 2, y + h / 2, w, h)
    add_link(c, PICS_URL, x, y, w, h)
    text(c, M, 46, top_text, BODY_FONT, 7.6, MUTED)
    text(c, DW - M, 46, 'full set: docs/pics  ·  click to open on GitHub', BODY_FONT, 7.6, MUTED, 'right')
    footer(c)


def slide_guides(c):
    light_bg(c)
    header(c, 17, 'DOCUMENTATION', 'Operator guides',
           'Two printable A4 guides: a calibrated joystick mode and a no-calibration pattern mode.')
    covers = [
        ('Joystick mode', 'docs/hand_teleop_guide.pdf', GUIDE_JOY, 'Palm joystick, pinch gripper, calibrated neutral.', TEAL, DW / 2 - 185),
        ('Pattern mode', 'docs/hand_teleop_patterns_guide.pdf', GUIDE_PAT, 'Static finger patterns, no calibration.', BLUE, DW / 2 + 185),
    ]
    for name, path, url, desc, color, x in covers:
        image(c, make_guide_cover(DOCS / Path(path).name, 'cover_' + Path(path).stem), x, 250, 180, 254)
        add_link(c, url, x - 90, 123, 180, 254)
        text(c, x, 100, name, HEAD_FONT, 14, INK, 'center')
        text(c, x, 84, path, MONO, 6.8, color, 'center')
        para(c, x - 90, 68, 180, desc, BODY_FONT, 7.6, INK2, 10)
    text(c, DW / 2, 46, 'Print at 100 % on A4 and keep next to the operator.', BODY_FONT, 7.6, MUTED, 'center')
    footer(c)


def slide_results(c):
    light_bg(c)
    header(c, 18, 'RESULTS', 'What worked, what we fixed',
           'The stack is usable for teaching and demos; the remaining limits are clear.')
    gap = 16
    cw = (CW - gap) / 2
    round_rect(c, M, 120, cw, 290, 14, fill=CARD, stroke=LINE)
    c.setFillColor(TEAL)
    c.rect(M, 407, cw, 3, stroke=0, fill=1)
    text(c, M + 18, 384, 'Works', HEAD_FONT, 15, INK)
    works = [
        'Two-hand detection and a clean live HUD.',
        'Pattern mode with no calibration.',
        'Base, arm and gripper reachable in one session.',
        'Deterministic stops and a watchdog.',
        'Reproducible guides, videos and screenshots.',
    ]
    y = 350
    for item in works:
        c.setFillColor(TEAL)
        c.circle(M + 22, y + 3, 1.8, stroke=0, fill=1)
        text(c, M + 30, y, item, BODY_FONT, 8.6, INK2)
        y -= 32

    x2 = M + cw + gap
    round_rect(c, x2, 120, cw, 290, 14, fill=CARD, stroke=LINE)
    c.setFillColor(ACCENT)
    c.rect(x2, 407, cw, 3, stroke=0, fill=1)
    text(c, x2 + 18, 384, 'Issues and fixes', HEAD_FONT, 15, INK)
    fixes = [
        ('Webcam 7–12 FPS', 'the camera, not MediaPipe, limits the loop'),
        ('WebM reports 1000 fps', 're-timed by real frame counts'),
        ('HUD middle dot', 'replaced with ASCII so OpenCV renders it'),
        ('Finger overlap', 'keep fingers separated; two-frame confirmation'),
        ('Next', 'real robot, faster camera, ONNX/TensorRT'),
    ]
    y = 350
    for title, body in fixes:
        text(c, x2 + 22, y, title, BOLD, 8.6, INK)
        text(c, x2 + 22, y - 13, body, BODY_FONT, 7.8, MUTED)
        y -= 40
    footer(c)


def slide_closing(c):
    dark_bg(c)
    c.setStrokeColor(col('#27313D'))
    c.setLineWidth(0.5)
    for gx in range(0, DW + 1, 40):
        c.line(gx, 0, gx, DH)
    for gy in range(0, DH + 1, 40):
        c.line(0, gy, DW, gy)
    c.setStrokeColor(col('#3A4656'))
    for r in (100, 150, 200):
        c.circle(DW / 2, DH / 2 + 20, r, stroke=1, fill=0)

    text(c, DW / 2, DH - 150, 'WEEK 4  ·  COMPLETE', BOLD, 7.6, GOLD, 'center', tracking=1.6)
    text(c, DW / 2, DH - 200, 'A complete vision-to-ROS hand stack', HEAD_FONT, 28, CARD, 'center')
    text(c, DW / 2, DH - 228, '21 landmarks  ·  two mappings  ·  one watchdog  ·  zero-calibration mode',
         BODY_FONT, 10, col('#9FB0C0'), 'center')

    chip(c, DW / 2 - 150, 170, 300, 28, 'OPEN THE REPOSITORY', TEAL, CARD, 9, BOLD)
    add_link(c, REPO_URL, DW / 2 - 150, 170, 300, 28)
    text(c, DW / 2, 140, REPO_URL, MONO, 7.6, col('#8A98A8'), 'center')

    text(c, DW / 2, 100, 'Joystick guide  ·  Pattern guide  ·  Videos  ·  Screenshots  ·  Code',
         BODY_FONT, 8, col('#7C8A99'), 'center')
    text(c, DW / 2, 50, 'Thank you', BOLD, 8, GOLD, 'center')


def build():
    pics = sorted((DOCS / 'pics').glob('*.png'))
    if len(pics) != 26:
        print('warning: expected 26 screenshots, found', len(pics))

    story_base = make_storyboard(DOCS / 'week4_base_gripper.mp4', [2, 10, 18, 26, 34, 44], 'base')
    story_arm = make_storyboard(DOCS / 'week4_arm.mp4', [2, 10, 18, 26, 34, 44], 'arm')

    group1 = [pics[i - 1] for i in [1, 2, 3, 4, 5, 6, 7, 12, 15, 16, 20, 22]]
    group2 = [pics[i - 1] for i in [8, 9, 10, 11, 13, 14, 17, 18, 19, 21, 23, 24, 25, 26]]
    gallery1 = make_gallery(group1, 4, 178, 100, 13, 7, 'gallery1')
    gallery2 = make_gallery(group2, 5, 150, 84, 12, 6, 'gallery2')

    c = canvas.Canvas(str(OUTPUT), pagesize=(DW, DH))
    c.setTitle('Week 4 — Hand-Gesture Teleoperation')
    c.setAuthor('Jackal Gen3 Lite project')
    c.setSubject('Vision, software and ROS for camera-space teleoperation')

    slide_title(c); c.showPage()
    slide_objectives(c); c.showPage()
    slide_architecture(c); c.showPage()
    slide_vision_landmarks(c); c.showPage()
    slide_vision_fingers(c); c.showPage()
    slide_software(c); c.showPage()
    slide_ros(c); c.showPage()
    slide_modes(c); c.showPage()
    slide_right_hand(c); c.showPage()
    slide_left_linear(c); c.showPage()
    slide_left_rotation(c); c.showPage()
    slide_safety(c); c.showPage()
    slide_video(c, 13, 'Demo — base and gripper', 'Right hand drives forward/back and turns; high five and fist drive the gripper.',
                story_base, VIDEO_BASE, 'Recorded live in Gazebo with the pattern node.')
    c.showPage()
    slide_video(c, 14, 'Demo — arm movement', 'Left hand selects X, Y, Z and rotation patterns while the right hand stays quiet.',
                story_arm, VIDEO_ARM, 'Recorded live in RViz with the camera view and HUD.')
    c.showPage()
    slide_gallery(c, 15, 'Screenshots — Gazebo and the robot',
                  'Substation, robot poses and the live simulation.',
                  gallery1, 'Gazebo world, robot and controller views from the recorded session.')
    c.showPage()
    slide_gallery(c, 16, 'Screenshots — RViz, camera and hand preview',
                  'RViz, D455 camera views, terminal output and hand landmarks.',
                  gallery2, 'All 26 screenshots are in docs/pics; these are the RViz, camera and hand-preview frames.')
    c.showPage()
    slide_guides(c); c.showPage()
    slide_results(c); c.showPage()
    slide_closing(c); c.showPage()
    c.save()
    print('wrote', OUTPUT)


if __name__ == '__main__':
    build()
