import time
from collections import deque
from dataclasses import dataclass, field

from jackal_gen3lite_teleop.hand_gestures import extended_fingers

FINGER_LETTERS = ('T', 'I', 'M', 'R', 'P')

RIGHT_BASE = {
    (0, 1, 0, 0, 0): ('forward', 1.0, 0.0),
    (0, 1, 1, 0, 0): ('back', -1.0, 0.0),
    (0, 1, 1, 1, 0): ('turn_right', 0.0, -1.0),
    (0, 1, 1, 1, 1): ('turn_left', 0.0, 1.0),
}

RIGHT_OTHER = {
    (1, 1, 1, 1, 1): ('gripper_open', 'gripper', 'open'),
    (0, 0, 0, 0, 0): ('gripper_close', 'gripper', 'close'),
    (1, 0, 0, 0, 0): ('pitch_up', 'pitch', 1.0),
}

LEFT_ACTIONS = {
    (0, 1, 0, 0, 0): ('+x', 'x', 1.0),
    (1, 1, 0, 0, 0): ('-x', 'x', -1.0),
    (0, 1, 1, 0, 0): ('+y', 'y', 1.0),
    (1, 1, 1, 0, 0): ('-y', 'y', -1.0),
    (0, 1, 1, 1, 0): ('+z', 'z', 1.0),
    (1, 1, 1, 1, 0): ('-z', 'z', -1.0),
    (0, 1, 1, 1, 1): ('+yaw', 'yaw', 1.0),
    (1, 1, 1, 1, 1): ('-yaw', 'yaw', -1.0),
    (0, 0, 0, 0, 1): ('+roll', 'roll', 1.0),
    (1, 0, 0, 0, 1): ('-roll', 'roll', -1.0),
    (1, 0, 0, 0, 0): ('pitch_down', 'pitch', -1.0),
}


@dataclass
class PatternCommand:
    base_linear: float = 0.0
    base_angular: float = 0.0
    arm_x: float = 0.0
    arm_y: float = 0.0
    arm_z: float = 0.0
    arm_roll: float = 0.0
    arm_pitch: float = 0.0
    arm_yaw: float = 0.0
    gripper: str | None = None
    stop_all: bool = False
    debug: dict = field(default_factory=dict)


def fingers_text(fingers):
    if fingers is None:
        return '. . . . .'
    return ' '.join(letter if value else '.'
                    for letter, value in zip(FINGER_LETTERS, fingers))


def classify_fingers(right_fingers, left_fingers):
    base_linear = 0.0
    base_angular = 0.0
    arm = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
    gripper = None
    right_action = None
    left_action = None

    if right_fingers is not None:
        if right_fingers in RIGHT_BASE:
            right_action, base_linear, base_angular = RIGHT_BASE[right_fingers]
        elif right_fingers in RIGHT_OTHER:
            right_action, kind, value = RIGHT_OTHER[right_fingers]
            if kind == 'gripper':
                gripper = value
            else:
                arm[kind] += value

    if left_fingers is not None and left_fingers in LEFT_ACTIONS:
        left_action, axis, value = LEFT_ACTIONS[left_fingers]
        arm[axis] += value

    arm['pitch'] = max(-1.0, min(1.0, arm['pitch']))
    return (
        base_linear,
        base_angular,
        arm,
        gripper,
        right_action,
        left_action,
    )


class PatternClassifier:
    def __init__(
        self,
        confirm_frames=2,
        lost_timeout=0.25,
        min_score=0.5,
    ):
        self.confirm_frames = max(1, int(confirm_frames))
        self.lost_timeout = float(lost_timeout)
        self.min_score = float(min_score)

        self.right_history = deque(maxlen=self.confirm_frames)
        self.left_history = deque(maxlen=self.confirm_frames)
        self.right_last_seen = 0.0
        self.left_last_seen = 0.0
        self.gripper_state = None

    def reset(self):
        self.right_history.clear()
        self.left_history.clear()
        self.right_last_seen = 0.0
        self.left_last_seen = 0.0
        self.gripper_state = None

    def select_hands(self, hands):
        left = None
        right = None
        for observation in hands:
            if observation.score < self.min_score:
                continue
            if observation.label == 'Right':
                if right is None or observation.score > right.score:
                    right = observation
            elif observation.label == 'Left':
                if left is None or observation.score > left.score:
                    left = observation
        return left, right

    def stable_pattern(self, history):
        if len(history) < self.confirm_frames:
            return None
        first = history[0]
        if first is None:
            return None
        if all(value == first for value in history):
            return first
        return None

    def update_gripper(self, desired):
        if desired is None:
            return None
        if desired != self.gripper_state:
            self.gripper_state = desired
            return desired
        return None

    def update(self, hands, now=None):
        if now is None:
            now = time.monotonic()

        left, right = self.select_hands(hands)
        right_fingers = extended_fingers(right) if right is not None else None
        left_fingers = extended_fingers(left) if left is not None else None

        if right is not None:
            self.right_last_seen = now
        if left is not None:
            self.left_last_seen = now

        self.right_history.append(right_fingers)
        self.left_history.append(left_fingers)
        stable_right = self.stable_pattern(self.right_history)
        stable_left = self.stable_pattern(self.left_history)

        linear, angular, arm, gripper, right_action, left_action = classify_fingers(
            stable_right, stable_left
        )

        command = PatternCommand(
            base_linear=linear,
            base_angular=angular,
            arm_x=arm['x'],
            arm_y=arm['y'],
            arm_z=arm['z'],
            arm_roll=arm['roll'],
            arm_pitch=arm['pitch'],
            arm_yaw=arm['yaw'],
            gripper=self.update_gripper(gripper),
        )

        both_lost = (
            right is None
            and left is None
            and now - max(self.right_last_seen, self.left_last_seen) > self.lost_timeout
        )
        if both_lost:
            command.base_linear = 0.0
            command.base_angular = 0.0
            command.arm_x = command.arm_y = command.arm_z = 0.0
            command.arm_roll = command.arm_pitch = command.arm_yaw = 0.0
            command.gripper = None
            command.stop_all = True

        command.debug = {
            'right': right is not None,
            'left': left is not None,
            'right_fingers': stable_right if stable_right is not None else right_fingers,
            'left_fingers': stable_left if stable_left is not None else left_fingers,
            'right_stable': stable_right is not None,
            'left_stable': stable_left is not None,
            'right_action': right_action,
            'left_action': left_action,
            'gripper_state': self.gripper_state,
            'stop_all': command.stop_all,
        }
        return command
