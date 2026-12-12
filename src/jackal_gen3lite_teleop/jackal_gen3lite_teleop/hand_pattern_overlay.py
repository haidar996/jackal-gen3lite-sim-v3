import cv2

from jackal_gen3lite_teleop.hand_overlay import draw_bar
from jackal_gen3lite_teleop.hand_patterns import fingers_text


def draw_pattern_hud(frame, command, fps, mirror):
    debug = command.debug
    lines = [
        'FPS %5.1f   mirror=%s' % (fps, mirror),
        'RIGHT %-3s  %s   %s' % (
            'yes' if debug['right'] else 'no',
            fingers_text(debug['right_fingers']),
            debug['right_action'] or '-',
        ),
        'LEFT  %-3s  %s   %s' % (
            'yes' if debug['left'] else 'no',
            fingers_text(debug['left_fingers']),
            debug['left_action'] or '-',
        ),
        'GRIP %-5s   STOP %-3s   R reset   Q quit' % (
            debug['gripper_state'] or '-',
            'YES' if command.stop_all else 'no',
        ),
    ]

    panel = frame.copy()
    cv2.rectangle(panel, (0, 0), (frame.shape[1], 6 + 24 * len(lines)), (0, 0, 0), -1)
    frame[:] = cv2.addWeighted(panel, 0.58, frame, 0.42, 0)

    for index, line in enumerate(lines):
        cv2.putText(
            frame,
            line,
            (10, 24 + index * 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (240, 240, 240),
            1,
            cv2.LINE_AA,
        )

    height = frame.shape[0]
    draw_bar(frame, 'linear', command.base_linear, 10, height - 60)
    draw_bar(frame, 'angular', command.base_angular, 10, height - 30)

    if command.stop_all:
        cv2.rectangle(frame, (0, 0), (frame.shape[1] - 1, frame.shape[0] - 1), (0, 0, 255), 4)
        cv2.putText(
            frame,
            'STOP ALL',
            (frame.shape[1] - 190, height - 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
