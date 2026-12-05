"""Detect a chessboard or ChArUco target for preview and pose checks."""
import cv2
import numpy as np
from types import SimpleNamespace

from calibration_target import CalibrationTarget


class CalibrationGuidance:
    def __init__(self, columns, rows, square_mm, marker_mm, kind='charuco'):
        self.columns = columns
        self.target = CalibrationTarget(SimpleNamespace(
            board=kind, columns=columns, rows=rows, square_size=square_mm,
            marker_size=marker_mm, dictionary='DICT_5X5_250', legacy_pattern=False))

    def detect(self, frame):
        if frame.ndim == 3:
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        height, width = frame.shape[:2]
        scale = min(1., 1280. / width)
        small = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else frame
        _, corners, ids = self.target.observe(small)
        if len(ids) == 0:
            return {'points': [], 'count': 0, 'hint': '未识别标定板'}
        points = corners.reshape(-1, 2) / np.array([small.shape[1], small.shape[0]], dtype=float)
        count = len(points)
        if count < 12:
            hint = '让标定板完整入镜并检查曝光'
        elif np.any(points.min(axis=0) < .025) or np.any(points.max(axis=0) > .975):
            hint = '标定板靠近画面边缘，请留出余量'
        elif np.prod(np.ptp(points, axis=0)) < .04:
            hint = '标定板偏小，可适当靠近相机'
        else:
            hint = '保持平稳；依次改变位置和倾角'
        # ChArUco 的角点 ID 按标定板坐标逐行排列；缺失角点不影响行号。
        ids = ids.reshape(-1)
        rows = ids // (self.columns - 1)
        columns = ids % (self.columns - 1)
        colored_points = np.column_stack((points, rows, columns)).tolist()
        return {'points': colored_points, 'count': count, 'hint': hint}
