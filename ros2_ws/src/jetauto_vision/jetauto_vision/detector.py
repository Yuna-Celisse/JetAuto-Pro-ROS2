"""Pure OpenCV color-block detector."""

from dataclasses import dataclass

import cv2
import numpy as np


DEFAULT_COLORS = {
    'red': [((0, 90, 55), (8, 255, 255)), ((170, 90, 55), (180, 255, 255))],
    'green': [
        ((36, 65, 40), (88, 255, 255)),
        # Keep shadowed green cube faces at close range where V drops low
        # while saturation remains high (black jaws and white table have S < 20).
        ((36, 100, 8), (88, 255, 45)),
    ],
    'blue': [((92, 75, 40), (132, 255, 255))],
}


@dataclass
class Detection:
    color: str
    u: float
    v: float
    width: float
    height: float
    area: float
    confidence: float
    bbox: tuple


def detect_target(image, min_area=250.0, max_area_fraction=0.45,
                  min_fill=0.30, min_dimension=10,
                  enabled_colors=None, roi=None, min_confidence=0.70,
                  max_aspect=3.0, high_gripper_view=False):
    """Return the largest valid red/green/blue block in BGR image."""
    if image is None or len(image.shape) != 3:
        return None
    height, width = image.shape[:2]
    if roi is None:
        roi = (0, 0, width, height)
    x0, y0, x1, y1 = [int(value) for value in roi]
    x0 = max(0, min(width, x0))
    x1 = max(0, min(width, x1))
    y0 = max(0, min(height, y0))
    y1 = max(0, min(height, y1))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return None
    region = image[y0:y1, x0:x1]
    hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
    kernel = np.ones((5, 5), np.uint8)
    allowed = list(enabled_colors or DEFAULT_COLORS.keys())
    best = None
    max_area = width * height * float(max_area_fraction)
    for color in allowed:
        if color not in DEFAULT_COLORS:
            continue
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in DEFAULT_COLORS[color]:
            mask |= cv2.inRange(hsv, np.array(low, dtype=np.uint8),
                                np.array(high, dtype=np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if not float(min_area) <= area <= max_area:
                continue
            bx, by, bw, bh = cv2.boundingRect(contour)
            if bw < min_dimension or bh < min_dimension:
                continue
            aspect = max(bw, bh) / float(min(bw, bh))
            fill = area / float(bw * bh)
            if aspect > float(max_aspect) or fill < float(min_fill):
                continue
            confidence = max(0.0, min(1.0, fill * min(1.0, area / 2500.0)))
            if confidence < float(min_confidence):
                continue
            moments = cv2.moments(contour)
            if moments['m00'] <= 0:
                continue
            cx = moments['m10'] / moments['m00'] + x0
            cy = moments['m01'] / moments['m00'] + y0
            # At the front high pose the green chassis enters from below.
            # Filter each full contour before ranking, never crop a large
            # chassis panel into a plausible smaller block.
            if high_gripper_view and color == 'green' and (
                    cy >= height * .75 or bw >= width * .47
                    or by + y0 + bh >= height - 2):
                continue
            candidate = Detection(
                color=color,
                u=float(cx),
                v=float(cy),
                width=float(bw),
                height=float(bh),
                area=area,
                confidence=float(confidence),
                bbox=(bx + x0, by + y0, bw, bh),
            )
            if best is None or candidate.area > best.area:
                best = candidate
    return best


def annotate(image, detection, grasp_u=None, grasp_v=None,
             tolerance=None, *, show_label=True):
    output = image.copy()
    if grasp_u is not None and grasp_v is not None:
        cv2.drawMarker(
            output, (int(grasp_u), int(grasp_v)), (0, 255, 255),
            cv2.MARKER_CROSS, 24, 2)
        if tolerance is not None:
            cv2.rectangle(
                output,
                (int(grasp_u - tolerance), int(grasp_v - tolerance)),
                (int(grasp_u + tolerance), int(grasp_v + tolerance)),
                (0, 255, 255), 1)
    if detection is not None:
        bx, by, bw, bh = detection.bbox
        cv2.rectangle(output, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
        cv2.circle(output, (int(detection.u), int(detection.v)), 4,
                   (0, 0, 255), -1)
        if not show_label:
            return output
        cv2.putText(
            output, '%s %.0f' % (detection.color, detection.area),
            (bx, max(18, by - 6)), cv2.FONT_HERSHEY_SIMPLEX, .55,
            (0, 255, 0), 2)
    return output
