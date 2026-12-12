import os
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_MODEL = REPO_ROOT / 'data/models/hand_landmarker.task'

WRIST = 0
THUMB_TIP = 4
INDEX_MCP = 5
INDEX_TIP = 8
MIDDLE_MCP = 9
PINKY_MCP = 17


@dataclass
class HandObservation:
    label: str
    score: float
    landmarks: np.ndarray
    world_landmarks: np.ndarray | None
    width: int
    height: int
    timestamp_ms: int

    @property
    def size(self):
        return float(np.linalg.norm(self.landmarks[MIDDLE_MCP] - self.landmarks[WRIST]))

    @property
    def size_px(self):
        points = self.pixels()
        return float(np.linalg.norm(points[MIDDLE_MCP, :2] - points[WRIST, :2]))

    @property
    def center(self):
        return self.landmarks.mean(axis=0)

    def pixels(self):
        points = self.landmarks.copy()
        points[:, 0] *= self.width
        points[:, 1] *= self.height
        return points

    def palm_normal(self):
        points = self.world_landmarks if self.world_landmarks is not None else self.landmarks
        normal = np.cross(points[INDEX_MCP] - points[WRIST], points[PINKY_MCP] - points[WRIST])
        length = float(np.linalg.norm(normal))
        if length < 1e-9:
            return np.zeros(3)
        return normal / length

    def pinch_distance(self):
        points = self.pixels()
        return float(np.linalg.norm(points[THUMB_TIP, :2] - points[INDEX_TIP, :2]))


class HandBackend:
    def process(self, frame_bgr, timestamp_ms=None):
        raise NotImplementedError

    def close(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


class MediaPipeBackend(HandBackend):
    def __init__(
        self,
        model_path=None,
        running_mode='video',
        num_hands=2,
        min_detection_confidence=0.5,
        min_presence_confidence=0.5,
        min_tracking_confidence=0.5,
        mirror=True,
        swap_handedness=None,
    ):
        path = Path(
            model_path
            or os.environ.get('HAND_LANDMARKER_MODEL')
            or DEFAULT_MODEL
        ).expanduser()
        if not path.is_file():
            raise FileNotFoundError(
                'hand landmarker model not found: %s' % path
            )

        if running_mode == 'video':
            mode = vision.RunningMode.VIDEO
        elif running_mode == 'image':
            mode = vision.RunningMode.IMAGE
        else:
            raise ValueError('running_mode must be video or image')

        self.running_mode = running_mode
        self.mode = mode
        self.mirror = bool(mirror)
        self.swap_handedness = (not self.mirror) if swap_handedness is None else bool(swap_handedness)
        self.last_timestamp_ms = 0

        options = vision.HandLandmarkerOptions(
            base_options=python.BaseOptions(model_asset_path=str(path)),
            running_mode=mode,
            num_hands=int(num_hands),
            min_hand_detection_confidence=float(min_detection_confidence),
            min_hand_presence_confidence=float(min_presence_confidence),
            min_tracking_confidence=float(min_tracking_confidence),
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)

    def process(self, frame_bgr, timestamp_ms=None):
        if frame_bgr is None or frame_bgr.size == 0:
            return []

        if self.mirror:
            frame_bgr = cv2.flip(frame_bgr, 1)

        rgb = np.ascontiguousarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
        height, width = rgb.shape[:2]
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        if timestamp_ms is None:
            timestamp_ms = time.monotonic_ns() // 1_000_000
        timestamp_ms = int(timestamp_ms)

        if self.mode == vision.RunningMode.VIDEO:
            if timestamp_ms <= self.last_timestamp_ms:
                timestamp_ms = self.last_timestamp_ms + 1
            self.last_timestamp_ms = timestamp_ms
            result = self.landmarker.detect_for_video(image, timestamp_ms)
        else:
            result = self.landmarker.detect(image)

        return self.convert(result, width, height, timestamp_ms)

    def convert(self, result, width, height, timestamp_ms):
        observations = []
        for index, hand in enumerate(result.hand_landmarks):
            if not hand:
                continue

            landmarks = np.array(
                [[point.x, point.y, point.z] for point in hand],
                dtype=np.float64,
            )
            world = None
            if index < len(result.hand_world_landmarks) and result.hand_world_landmarks[index]:
                world = np.array(
                    [[point.x, point.y, point.z] for point in result.hand_world_landmarks[index]],
                    dtype=np.float64,
                )

            label = 'Unknown'
            score = 0.0
            if index < len(result.handedness) and result.handedness[index]:
                category = result.handedness[index][0]
                label = category.category_name
                score = float(category.score)

            if self.swap_handedness:
                label = {'Left': 'Right', 'Right': 'Left'}.get(label, label)

            observations.append(HandObservation(
                label=label,
                score=score,
                landmarks=landmarks,
                world_landmarks=world,
                width=width,
                height=height,
                timestamp_ms=timestamp_ms,
            ))
        return observations

    def close(self):
        if getattr(self, 'landmarker', None) is not None:
            self.landmarker.close()
            self.landmarker = None
