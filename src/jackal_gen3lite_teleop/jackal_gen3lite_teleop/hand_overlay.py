import cv2
from mediapipe.tasks.python import vision

CONNECTIONS = [
    (connection.start, connection.end)
    for connection in vision.HandLandmarksConnections.HAND_CONNECTIONS
]

COLORS = {
    'Left': (255, 160, 0),
    'Right': (0, 220, 0),
}


def draw_hand(frame, observation, color):
    height, width = frame.shape[:2]
    points = [
        (int(point[0] * width), int(point[1] * height))
        for point in observation.landmarks
    ]
    for start, end in CONNECTIONS:
        cv2.line(frame, points[start], points[end], color, 1, cv2.LINE_AA)
    for point in points:
        cv2.circle(frame, point, 2, color, -1, cv2.LINE_AA)
    cv2.putText(
        frame,
        '%s %.2f' % (observation.label, observation.score),
        (points[0][0] + 6, points[0][1] + 6),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        color,
        1,
        cv2.LINE_AA,
    )


def draw_marker(frame, base_neutral):
    if base_neutral is None:
        return
    height, width = frame.shape[:2]
    x = int(base_neutral[0] * width)
    y = int(base_neutral[1] * height)
    cv2.drawMarker(frame, (x, y), (0, 255, 255), cv2.MARKER_CROSS, 14, 1)
    cv2.circle(frame, (x, y), 26, (0, 255, 255), 1)


def draw_bar(frame, label, value, x, y, width=180, height=14):
    cv2.rectangle(frame, (x, y), (x + width, y + height), (50, 50, 50), -1)
    middle = x + width // 2
    cv2.line(frame, (middle, y), (middle, y + height), (210, 210, 210), 1)
    length = int((width // 2 - 2) * max(-1.0, min(1.0, value)))
    color = (0, 200, 0) if value >= 0 else (0, 120, 255)
    if length > 0:
        cv2.rectangle(frame, (middle, y + 2), (middle + length, y + height - 2), color, -1)
    elif length < 0:
        cv2.rectangle(frame, (middle + length, y + 2), (middle, y + height - 2), color, -1)
    cv2.putText(
        frame,
        '%s %+.2f' % (label, value),
        (x, y - 5),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (230, 230, 230),
        1,
        cv2.LINE_AA,
    )


def draw_hud(frame, command, fps, sign_mode, mirror):
    debug = command.debug
    height = frame.shape[0]
    lines = [
        'FPS %5.1f   sign=%s   mirror=%s' % (fps, sign_mode, mirror),
        'LEFT  %-3s fingers=%s axis=%s value=%+.0f' % (
            'yes' if debug['left'] else 'no',
            debug['left_fingers'],
            command.arm_axis,
            command.arm_value,
        ),
        'RIGHT %-3s fingers=%s pinch=%s' % (
            'yes' if debug['right'] else 'no',
            debug['right_fingers'],
            '--' if debug['pinch'] is None else '%.2f' % debug['pinch'],
        ),
        'GRIP  %-5s state=%s' % (
            command.gripper or '-',
            debug['gripper_state'],
        ),
        'C calibrate   R reset   Q quit',
    ]

    panel = frame.copy()
    cv2.rectangle(panel, (0, 0), (frame.shape[1], 6 + 24 * len(lines)), (0, 0, 0), -1)
    frame[:] = cv2.addWeighted(panel, 0.55, frame, 0.45, 0)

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


def draw_message(frame, text, y=None):
    if y is None:
        y = frame.shape[0] - 80
    cv2.putText(
        frame,
        text,
        (10, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
