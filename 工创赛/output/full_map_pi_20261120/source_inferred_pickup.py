"""Infer the missing task color only for a physically observed pickup candidate."""
from collections import Counter
import math

import cv2


class MissingColorPickup:
    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self):
        self.context = None
        self.last_time = None
        self.previous_colors = set()
        self.known_colors = set()

    @staticmethod
    def choose_missing(task, known):
        if len(task) != 3 or len(set(task)) != 3 or len(known) != 2:
            return None
        missing = set(task) - known
        return next(iter(missing)) if len(missing) == 1 else None

    def observe(self, frame, detection, status, timestamp):
        task = tuple(status['colors'])
        context = (status['run'], task)
        if context != self.context:
            self.reset()
            self.context = context
        if not detection.get('calibrated') or not math.isfinite(timestamp):
            self.previous_colors.clear()
            return detection, None
        regions = detection.get('regions', [])
        counts = Counter(r['color_id'] for r in regions)
        current = {color for color in task if counts[color] == 1}
        interval = self.config['motion']['maximum_frame_interval_s']
        if self.last_time is not None and 0 < timestamp - self.last_time <= interval:
            self.known_colors.update(current & self.previous_colors)
        self.last_time = timestamp
        self.previous_colors = current
        target = task[status['item']]
        if counts[target] or self.choose_missing(task, self.known_colors - {target}) != target:
            return detection, None
        if any(counts[color] > 1 for color in task):
            return detection, None
        hits = self.find_occupancy(frame, regions)
        if len(hits) != 1:
            return detection, None
        region, x, y, area = hits[0]
        candidate = dict(color_id=target, name='task_inferred', center_x_px=x,
                         center_y_px=y, area_px=area, inferred=True)
        return dict(detection, regions=[*regions, candidate]), dict(color=target, region=region)

    def find_occupancy(self, frame, regions):
        limits = self.config['detection']
        margin = limits['slot_interior_margin_px']
        candidates = []
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        for name in ('left', 'right', 'down'):
            rect = self.config['regions'][name]
            x, y = rect['x'], rect['y']
            width, height = rect['width'], rect['height']
            if any(x <= r['center_x_px'] < x + width and
                   y <= r['center_y_px'] < y + height for r in regions):
                continue
            roi = gray[y:y + height, x:x + width]
            if roi.shape != (height, width):
                continue
            blur = cv2.GaussianBlur(roi, (5, 5), 0)
            _, bright = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
            for mask in (bright, cv2.bitwise_not(bright)):
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                for contour in contours:
                    area = cv2.contourArea(contour)
                    if not limits['minimum_area_px'] <= area <= limits['maximum_area_px']:
                        continue
                    left, top, w, h = cv2.boundingRect(contour)
                    if left <= 0 or top <= 0 or left + w >= width or top + h >= height:
                        continue
                    if min(w, h) < limits['minimum_dimension_px'] or max(w, h) > limits['maximum_dimension_px']:
                        continue
                    if max(w, h) / min(w, h) > limits['maximum_aspect_ratio']:
                        continue
                    hull = cv2.contourArea(cv2.convexHull(contour))
                    if not hull or area / hull < limits['minimum_solidity'] or area / (w * h) < limits['minimum_extent']:
                        continue
                    m = cv2.moments(contour)
                    cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
                    if margin <= cx <= width - margin and margin <= cy <= height - margin:
                        candidates.append((name, x + cx, y + cy, area))
        return candidates
