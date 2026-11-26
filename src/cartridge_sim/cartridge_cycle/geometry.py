"""Cartesian pose and support measurements shared by the station nodes."""

from dataclasses import dataclass, replace
import math

import numpy as np

from cartridge_cycle.layout import HALF_CART, HANDLE_OFFSET, carrier_seats, wrap


def rotation(q):
    values = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(values)
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError('Invalid orientation')
    x, y, z, w = values / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def xyz(v):
    return np.array([v.x, v.y, v.z])


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def yaw_of(q):
    m = rotation(q)
    return math.atan2(m[1, 0], m[0, 0])


@dataclass
class Body:
    p: np.ndarray
    r: np.ndarray
    stamp: int

    @classmethod
    def from_transform(cls, message):
        return cls(xyz(message.transform.translation), rotation(message.transform.rotation),
                   stamp_ns(message.header.stamp))

    @property
    def yaw(self):
        return math.atan2(self.r[1, 0], self.r[0, 0])

    @property
    def handle(self):
        return self.p + self.r @ HANDLE_OFFSET


CORNERS = np.array([(x, y, 0.) for x in (-HALF_CART[0], HALF_CART[0])
                    for y in (-HALF_CART[1], HALF_CART[1])])


def measured_carrier_seat(carrier, name):
    seat = carrier_seats(0.0, 0.0, 0.0)[name]
    x, y, z = carrier.p + carrier.r @ [seat.x, seat.y, seat.z]
    # The long axis of each bay is the carrier's lateral axis.
    axes = np.column_stack((carrier.r[:, 1], -carrier.r[:, 0], carrier.r[:, 2]))
    return replace(seat, x=x, y=y, z=z, yaw=math.atan2(axes[1, 0], axes[0, 0]),
                   lip=z + (seat.lip - seat.z), basis=axes)


def footprint(body, seat):
    corners = CORNERS @ body.r.T + body.p
    if seat.basis is None:
        px, py = seat.local(corners[:, 0], corners[:, 1])
        z = corners[:, 2] - seat.z
    else:
        px, py, z = ((corners - (seat.x, seat.y, seat.z)) @ seat.basis).T
    margin = min(seat.half_x - np.max(np.abs(px)), seat.half_y - np.max(np.abs(py)))
    return float(margin), float(min(z)), float(max(z))


def on_seat(body, seat):
    margin, low, high = footprint(body, seat)
    return margin >= -0.003 and -0.004 <= low <= 0.004 and high <= 0.008


def axis_error(yaw, reference):
    """Signed angle to the closest parallel orientation."""
    angle = wrap(yaw - reference)
    return (angle + math.pi/2) % math.pi - math.pi/2
