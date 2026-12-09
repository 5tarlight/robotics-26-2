"""Camera-only black-line tracking and red transverse stop-line detection."""

from dataclasses import dataclass

import numpy as np


STOP_ROW = 0.65
STOP_CONFIRM_FRAMES = 3


@dataclass(frozen=True)
class Observation:
    line_error: float | None
    stop_row: float | None


def observe(image):
    height, width = image.shape[:2]
    r, g, b = image[..., :3].astype(np.int16).transpose(2, 0, 1)
    red = (r >= 105) & (r >= 1.65 * g) & (r >= 1.55 * b)
    # The red marker is transverse and spans most of the camera's field of view.
    stop_rows = np.flatnonzero((red.mean(axis=1) > 0.43) & (np.arange(height) >= height * 0.30))
    stop_row = float(np.median(stop_rows) / (height - 1)) if len(stop_rows) >= 3 else None

    # Look beyond the bumper and the box, using several rows to reject speckles.
    begin, end = int(height * 0.34), int(height * 0.66)
    roi = image[begin:end, :, :3].astype(np.int16)
    dark = (roi.max(axis=2) < 92) & (np.ptp(roi, axis=2) < 30)
    counts = dark.sum(axis=1)
    valid = (counts >= width * 0.015) & (counts <= width * 0.29)
    if np.count_nonzero(valid) < 5:
        return Observation(None, stop_row)
    centers = (dark[valid] @ np.arange(width)) / counts[valid]
    error = (np.median(centers) - (width - 1) / 2) / (width / 2)
    return Observation(float(error), stop_row)


class Follower:
    def __init__(self):
        self.observation = Observation(None, None)
        self.stop_frames = 0
        self.docked = False

    def accept(self, image):
        if self.docked:
            return 0.0, 0.0
        self.observation = observe(image)
        error, stop_row = self.observation.line_error, self.observation.stop_row
        if stop_row is not None and stop_row >= STOP_ROW:
            self.stop_frames += 1
            self.docked = self.stop_frames >= STOP_CONFIRM_FRAMES
            return 0.0, 0.0
        self.stop_frames = 0
        if error is None:
            return (0.07, 0.0) if stop_row is not None else (0.0, 0.0)
        speed = 0.085 if stop_row is not None else max(0.12, 0.28 - 0.20 * abs(error))
        return speed, max(-1.50, min(1.50, -3.1 * error))
