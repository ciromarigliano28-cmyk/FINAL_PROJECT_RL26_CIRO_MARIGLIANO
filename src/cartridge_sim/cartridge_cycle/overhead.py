"""RGB color classification and overlay rendering for the station overhead cameras."""

from dataclasses import dataclass
import math

import cv2
import numpy as np

from cartridge_cycle.geometry import on_seat
from cartridge_cycle.layout import (CHARGED, FRONT_HEIGHT, FRONT_OFFSET, HALF_CART, SPENT,
                                    rotate_xy)


@dataclass(frozen=True)
class SeenCartridge:
    state: str
    x: float
    y: float
    yaw: float


class Projection:
    def __init__(self, intrinsics, distortion, origin, axes):
        self.k = np.asarray(intrinsics, dtype=float).reshape(3, 3)
        self.d = np.asarray(distortion, dtype=float)
        self.origin = np.asarray(origin, dtype=float)
        self.axes = np.asarray(axes, dtype=float)
        if self.k[0, 0] <= 0 or self.k[1, 1] <= 0 or self.axes[2, 2] > -0.98:
            raise ValueError('Invalid overhead intrinsics or optical TF')

    def pixels(self, points):
        optical = (np.asarray(points, dtype=float) - self.origin) @ self.axes
        pixels, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.d)
        return np.rint(pixels.reshape(-1, 2)).astype(np.int32)


def _polygon_mask(shape, polygon):
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.fillConvexPoly(mask, polygon, 255)
    return mask


def _classify_region(hsv, cyan_mask, orange_mask, polygon):
    roi = _polygon_mask(hsv.shape, polygon)
    area = int(cv2.countNonZero(roi))
    if area < 20:
        return None
    cyan = int(cv2.countNonZero(cv2.bitwise_and(cyan_mask, roi)))
    orange = int(cv2.countNonZero(cv2.bitwise_and(orange_mask, roi)))
    best = max(cyan, orange)
    if best < 18:
        return None
    if cyan > 1.5 * orange:
        return CHARGED
    if orange > 1.5 * cyan:
        return SPENT
    return None


def classify_snapshot(image, projection, seats, bodies):
    """Classify cartridge charge state from RGB pixels around measured Gazebo poses."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    cyan_mask = cv2.inRange(hsv, (80, 95, 55), (112, 255, 255))
    orange_mask = cv2.inRange(hsv, (2, 115, 65), (28, 255, 255))

    seen = {}
    assigned = {}
    for name, seat in seats.items():
        on_this = [model for model, body in bodies.items() if on_seat(body, seat)]
        if len(on_this) > 1:
            raise ValueError(f'Multiple cartridges detected on {name}: {on_this}')
        if not on_this:
            seen[name] = None
            continue
        model = on_this[0]
        body = bodies[model]
        # Project a generous window around the painted status face of this cartridge.
        corners = []
        for u in (-HALF_CART[0], HALF_CART[0]):
            for v in (FRONT_OFFSET - 0.04, FRONT_OFFSET + 0.04):
                dx, dy = rotate_xy(u, v, body.yaw)
                corners.append((body.p[0] + dx, body.p[1] + dy, body.p[2] + FRONT_HEIGHT))
        # Order corners clockwise for fillConvexPoly.
        ordered = [corners[0], corners[2], corners[3], corners[1]]
        polygon = projection.pixels(ordered)
        state = _classify_region(hsv, cyan_mask, orange_mask, polygon)
        if state is None:
            # Fallback to the full cartridge top projection in case of viewing angle.
            full = []
            for u, v in ((-HALF_CART[0], -HALF_CART[1]), (HALF_CART[0], -HALF_CART[1]),
                         (HALF_CART[0], HALF_CART[1]), (-HALF_CART[0], HALF_CART[1])):
                dx, dy = rotate_xy(u, v, body.yaw)
                full.append((body.p[0] + dx, body.p[1] + dy, body.p[2] + FRONT_HEIGHT))
            state = _classify_region(hsv, cyan_mask, orange_mask, projection.pixels(full))
        if state is None:
            raise ValueError(f'Could not classify RGB color for {model} on {name}')
        seen[name] = SeenCartridge(state, float(body.p[0]), float(body.p[1]), float(body.yaw))
        assigned[name] = model
    return seats, seen, assigned


def draw_snapshot(image, projection, seats, occupied):
    preview = image.copy()

    def outline(x, y, z, yaw, half_x, half_y, color):
        corners = []
        for u, v in ((-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)):
            dx, dy = rotate_xy(u, v, yaw)
            corners.append((x + dx, y + dy, z))
        polygon = projection.pixels(corners)
        cv2.polylines(preview, [polygon], True, color, 2, cv2.LINE_AA)
        return polygon

    for name, seat in seats.items():
        green = (100, 235, 160)
        polygon = outline(seat.x, seat.y, seat.lip, seat.yaw, seat.half_x, seat.half_y, green)
        item = occupied[name]
        color = green
        if item:
            color = (255, 195, 40) if item.state == CHARGED else (35, 160, 255)
            outline(item.x, item.y, seat.z + FRONT_HEIGHT, item.yaw, *HALF_CART, color)
        label = f'{name} | {item.state if item else "empty"}'
        top = polygon[polygon[:, 1].argmin()]
        anchor = (max(4, int(polygon[:, 0].min())), max(17, int(top[1]) - 6))
        cv2.putText(preview, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.52, (15, 15, 15), 4, cv2.LINE_AA)
        cv2.putText(preview, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2, cv2.LINE_AA)
    return preview
