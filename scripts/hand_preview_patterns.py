#!/usr/bin/env python3
import argparse
import sys
import time
from pathlib import Path

import cv2

REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = REPO_ROOT / 'src' / 'jackal_gen3lite_teleop'
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from jackal_gen3lite_teleop.hand_backend import MediaPipeBackend
from jackal_gen3lite_teleop.hand_overlay import (
    COLORS,
    draw_hand,
    draw_message,
)
from jackal_gen3lite_teleop.hand_pattern_overlay import draw_pattern_hud
from jackal_gen3lite_teleop.hand_patterns import PatternClassifier


def open_camera(index, width, height):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise SystemExit('could not open camera %d' % index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def state_key(command):
    debug = command.debug
    return (
        debug['right_fingers'],
        debug['left_fingers'],
        debug['right_action'],
        debug['left_action'],
        debug['gripper_state'],
        command.stop_all,
    )


def parse_args():
    parser = argparse.ArgumentParser(description='Pattern-based hand teleop preview')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--model', default=None)
    parser.add_argument('--confirm-frames', type=int, default=2)
    parser.add_argument('--lost-timeout', type=float, default=0.25)
    parser.add_argument('--min-score', type=float, default=0.5)
    parser.add_argument('--no-mirror', action='store_true')
    parser.add_argument('--swap-handedness', action='store_true')
    parser.add_argument('--headless', action='store_true')
    return parser.parse_args()


def main():
    args = parse_args()
    mirror = not args.no_mirror
    cap = open_camera(args.camera, args.width, args.height)
    backend = MediaPipeBackend(
        model_path=args.model,
        running_mode='video',
        mirror=mirror,
        swap_handedness=args.swap_handedness,
    )
    classifier = PatternClassifier(
        confirm_frames=args.confirm_frames,
        lost_timeout=args.lost_timeout,
        min_score=args.min_score,
    )

    print('Pattern hand preview')
    print('  RIGHT: index=fwd  index+middle=back  +ring=turn R  +pinky=turn L')
    print('         all five=gripper open  fist=gripper close  thumb=pitch up')
    print('  LEFT:  index=+X  index+thumb=-X  index+middle=+Y  +thumb=-Y')
    print('         +ring=+Z  +thumb=-Z  +pinky=+YAW  all five=-YAW')
    print('         pinky=+roll  pinky+thumb=-roll  thumb=pitch down')
    print('  R = reset   Q or ESC = quit')

    fps = 0.0
    previous = time.perf_counter()
    last_signature = None
    message = ''
    message_until = 0.0
    last_headless_print = 0.0

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print('camera read failed')
                break

            hands = backend.process(frame)
            command = classifier.update(hands)

            now = time.perf_counter()
            delta = max(now - previous, 1e-6)
            previous = now
            fps = 0.9 * fps + 0.1 / delta

            display = cv2.flip(frame, 1) if mirror else frame.copy()
            for observation in hands:
                draw_hand(display, observation, COLORS.get(observation.label, (200, 200, 200)))
            draw_pattern_hud(display, command, fps, mirror)

            current = state_key(command)
            if current != last_signature:
                debug = command.debug
                print(
                    'right=%s fingers=%s action=%s | left=%s fingers=%s action=%s | '
                    'grip=%s stop=%s' % (
                        'yes' if debug['right'] else 'no',
                        debug['right_fingers'],
                        debug['right_action'],
                        'yes' if debug['left'] else 'no',
                        debug['left_fingers'],
                        debug['left_action'],
                        debug['gripper_state'],
                        command.stop_all,
                    ),
                    flush=True,
                )
                last_signature = current

            if time.monotonic() < message_until:
                draw_message(display, message)

            if args.headless:
                if time.monotonic() - last_headless_print > 0.5:
                    debug = command.debug
                    print(
                        'base=(%+.0f,%+.0f) arm=(%+.0f,%+.0f,%+.0f,%+.0f,%+.0f,%+.0f) '
                        'grip=%s stop=%s' % (
                            command.base_linear,
                            command.base_angular,
                            command.arm_x,
                            command.arm_y,
                            command.arm_z,
                            command.arm_roll,
                            command.arm_pitch,
                            command.arm_yaw,
                            debug['gripper_state'],
                            command.stop_all,
                        ),
                        flush=True,
                    )
                    last_headless_print = time.monotonic()
                continue

            cv2.imshow('Pattern hand preview', display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('r'):
                classifier.reset()
                message = 'patterns reset'
                message_until = time.monotonic() + 1.5
                print('patterns reset', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        backend.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
