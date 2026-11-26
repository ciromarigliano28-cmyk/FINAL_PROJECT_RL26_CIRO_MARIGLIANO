"""RGB snapshot of the carrier (two bays) and local fixtures."""

from dataclasses import dataclass, replace
import math

import cv2
import numpy as np

from cartridge_cycle.geometry import axis_error
from cartridge_cycle.layout import (BAY_LIP, BAY_RAIL_Y, CHARGED, FIXTURE_RAIL_THICKNESS,
                                   FRONT_HEIGHT, FRONT_OFFSET, HALF_CART, SPENT, carrier_seats,
                                   rotate_xy, wrap)


@dataclass(frozen=True)
class Rectangle:
    x: float
    y: float
    yaw: float
    length: float
    width: float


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

    def world(self, pixels, height):
        rays = cv2.undistortPoints(pixels.astype(np.float32), self.k, self.d).reshape(-1, 2)
        rays = np.column_stack((rays, np.ones(len(rays)))) @ self.axes.T
        distance = (height - self.origin[2]) / rays[:, 2]
        return (self.origin + distance[:, None] * rays)[:, :2]

    def pixels(self, points):
        optical = (np.asarray(points) - self.origin) @ self.axes
        pixels, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.d)
        return np.rint(pixels.reshape(-1, 2)).astype(np.int32)


def rectangles(mask, projection, height):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        if cv2.contourArea(contour) < 30:
            continue
        points = projection.world(contour, height)
        center, (width, length), degrees = cv2.minAreaRect(points.astype(np.float32))
        if width > length:
            length, width = width, length
        else:
            degrees += 90.0
        yield Rectangle(*center, math.radians(degrees), length, width)


def one_rail(rails, x, y, yaw, length, tolerance):
    matches = [rail for rail in rails if math.hypot(rail.x - x, rail.y - y) <= tolerance
               and abs(axis_error(rail.yaw, yaw)) <= math.radians(10)
               and 0.76*length <= rail.length <= 1.14*length and 0.012 <= rail.width <= 0.062]
    if len(matches) != 1:
        raise ValueError(f'Rail at ({x:.2f}, {y:.2f}) is missing or ambiguous')
    return matches[0]


def fitted_carrier(mask, projection, station):
    nominal_x, nominal_y, heading = station.carrier_dock
    rails = list(rectangles(mask, projection, BAY_LIP))
    # Outer guide rails are visible even when a cartridge hides an inner rail.
    # Their separation fixes both bays in the detected carrier coordinate system.
    outer = []
    for side in (BAY_RAIL_Y[0], BAY_RAIL_Y[-1]):
        dx, dy = rotate_xy(0.0, side, heading)
        outer.append(one_rail(rails, nominal_x + dx, nominal_y + dy, heading, 0.58, 0.14))
    a, b = outer
    separation = math.hypot(b.x-a.x, b.y-a.y)
    if abs(separation - (BAY_RAIL_Y[-1]-BAY_RAIL_Y[0])) > 0.028:
        raise ValueError('Camera rail separation differs from the carrier')
    yaw = wrap(math.atan2(b.y-a.y, b.x-a.x) - math.pi/2)
    if abs(wrap(yaw - heading)) > math.radians(8):
        raise ValueError('Carrier is outside the docking heading')
    return carrier_seats((a.x+b.x)/2, (a.y+b.y)/2, yaw)


def fitted_fixture(mask, projection, name, seat):
    rails = list(rectangles(mask, projection, seat.lip))
    offset = seat.half_y + FIXTURE_RAIL_THICKNESS / 2
    length = 2 * seat.half_x
    a, b = [one_rail(rails, *seat.point(0, sign*offset), seat.yaw, length, 0.045)
            for sign in (-1, 1)]
    if abs(math.hypot(b.x-a.x, b.y-a.y) - 2*offset) > 0.024:
        raise ValueError(f'Guide spacing rejected for {name}')
    yaw = wrap(math.atan2(b.y-a.y, b.x-a.x) - math.pi/2)
    return replace(seat, x=(a.x+b.x)/2, y=(a.y+b.y)/2, yaw=yaw)


def detect(image, projection, station):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    guides = cv2.inRange(hsv, (132, 105, 62), (167, 255, 255))
    seats = fitted_carrier(guides, projection, station)
    seats.update({name: fitted_fixture(guides, projection, name, seat)
                  for name, seat in station.seats.items()})
    masks = {CHARGED: cv2.inRange(hsv, (83, 116, 65), (108, 255, 255)),
             SPENT: cv2.inRange(hsv, (3, 138, 78), (25, 255, 255))}
    # The painted front face has a known height and an offset from the handle.
    at_height = {(state, z): list(rectangles(mask, projection, z + FRONT_HEIGHT))
                 for state, mask in masks.items() for z in {seat.z for seat in seats.values()}}
    occupied = {}
    for name, seat in seats.items():
        candidates = []
        for state in masks:
            for face in at_height[state, seat.z]:
                if not (0.28 <= face.length <= 0.40 and 0.018 <= face.width <= 0.082):
                    continue
                if abs(axis_error(face.yaw, seat.yaw)) > math.radians(12):
                    continue
                for yaw in (face.yaw, wrap(face.yaw + math.pi)):
                    dx, dy = rotate_xy(0.0, FRONT_OFFSET, yaw)
                    x, y = face.x - dx, face.y - dy
                    along, across = seat.local(x, y)
                    if abs(along) <= 0.050 and abs(across) <= 0.075:
                        candidates.append(SeenCartridge(state, x, y, yaw))
        if len(candidates) > 1:
            raise ValueError(f'Ambiguous cartridge in {name}')
        occupied[name] = candidates[0] if candidates else None
    return seats, occupied


def draw_snapshot(image, projection, snapshot):
    preview = image.copy()
    seats, occupied = snapshot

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
        cv2.putText(preview, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.56, (15, 15, 15), 4, cv2.LINE_AA)
        cv2.putText(preview, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.56, color, 2, cv2.LINE_AA)
    return preview


def stable_snapshot(previous, current):
    if previous is None:
        return False
    for name, seat in current[0].items():
        before = previous[0][name]
        if math.hypot(seat.x-before.x, seat.y-before.y) > 0.006 or abs(wrap(seat.yaw-before.yaw)) > 0.035:
            return False
        old, new = previous[1][name], current[1][name]
        if (old is None) != (new is None):
            return False
        if new and (old.state != new.state or math.hypot(old.x-new.x, old.y-new.y) > 0.006
                    or abs(wrap(old.yaw-new.yaw)) > 0.035):
            return False
    return True
