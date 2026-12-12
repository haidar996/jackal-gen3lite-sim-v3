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
from jackal_gen3lite_teleop.hand_gestures import GestureClassifier
from jackal_gen3lite_teleop.hand_overlay import (
    COLORS,
    draw_hand,
    draw_hud,
    draw_marker,
    draw_message,
)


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


def discrete_signature(command):
    debug = command.debug
    return (
        command.arm_axis,
        round(command.arm_value),
        command.gripper,
        command.stop_all,
        debug['left'],
        debug['right'],
        debug['left_fingers'],
        debug['right_fingers'],
    )


def parse_args():
    parser = argparse.ArgumentParser(description='Week 4 hand gesture preview')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--model', default=None)
    parser.add_argument('--sign-mode', choices=('height', 'palm'), default='height')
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
    classifier = GestureClassifier(sign_mode=args.sign_mode)

    print('MediaPipe hand preview')
    print('  C = calibrate base center and arm neutral height')
    print('  R = reset classifier')
    print('  Q or ESC = quit')
    if mirror:
        print('  camera image is mirrored; use --no-mirror to disable')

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
            draw_marker(display, classifier.base_neutral)
            draw_hud(display, command, fps, args.sign_mode, mirror)

            signature = discrete_signature(command)
            if signature != last_signature:
                debug = command.debug
                print(
                    'left=%s fingers=%s axis=%s value=%+.0f | '
                    'right=%s fingers=%s pinch=%s | grip=%s stop=%s' % (
                        'yes' if debug['left'] else 'no',
                        debug['left_fingers'],
                        command.arm_axis,
                        command.arm_value,
                        'yes' if debug['right'] else 'no',
                        debug['right_fingers'],
                        '--' if debug['pinch'] is None else '%.2f' % debug['pinch'],
                        command.gripper or '-',
                        command.stop_all,
                    ),
                    flush=True,
                )
                last_signature = signature

            if time.monotonic() < message_until:
                draw_message(display, message)

            if args.headless:
                if time.monotonic() - last_headless_print > 0.5:
                    print(
                        'base=(%+.2f,%+.2f) axis=%s value=%+.0f grip=%s stop=%s' % (
                            command.base_linear,
                            command.base_angular,
                            command.arm_axis,
                            command.arm_value,
                            command.gripper or '-',
                            command.stop_all,
                        ),
                        flush=True,
                    )
                    last_headless_print = time.monotonic()
                continue

            cv2.imshow('Week 4 hand preview', display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('c'):
                classifier.calibrate(hands)
                message = 'calibrated' if classifier.calibrated else 'show both hands'
                message_until = time.monotonic() + 1.5
                print('calibration: ' + message, flush=True)
            elif key == ord('r'):
                classifier.reset()
                message = 'classifier reset'
                message_until = time.monotonic() + 1.5
                print('classifier reset', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        backend.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
