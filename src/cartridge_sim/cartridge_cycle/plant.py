"""Machine consumption and charger dwell measured on the simulation clock."""

from dataclasses import dataclass
import json
import math
import re
import subprocess
import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from cartridge_cycle.geometry import footprint, on_seat
from cartridge_cycle.layout import (CARTRIDGE_MODELS, CHARGED, CHARGER, MACHINE, SPENT,
                                    STATE_COLORS, STATE_VISUAL, cartridge_body_link)
from cartridge_cycle.runtime import Stable


@dataclass
class Cartridge:
    state: str
    seat: str = ''
    inserted: float = 0.0
    due: float = 0.0
    process: object = None
    color_deadline: float = 0.0


def material_command(model, state):
    r, g, b = STATE_COLORS[state]
    color = f'r: {r} g: {g} b: {b} a: 1'
    emission = f'r: {0.20*r} g: {0.20*g} b: {0.20*b} a: 1'
    request = (f'name: "{STATE_VISUAL}" parent_name: "{cartridge_body_link(model)}" '
               f'material {{ ambient {{ {color} }} diffuse {{ {color} }} emissive {{ {emission} }} }}')
    return ['ign', 'service', '-s', '/world/workshop/visual_config',
            '--reqtype', 'ignition.msgs.Visual', '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '2500', '--req', request]


class Plant:
    def __init__(self, node, feedback):
        self.node, self.feedback = node, feedback
        self.consume = node.declare_parameter('consume_seconds', 0.0).value
        self.recharge = node.declare_parameter('recharge_seconds', 0.0).value
        if not all(math.isfinite(value) and 0 <= value <= 900 for value in (self.consume, self.recharge)):
            raise ValueError('Process times must be between 0 (automatic) and 900 simulated seconds')
        self.estimated_consume = 90.0
        self.estimated_recharge = 45.0
        self.items = {name: Cartridge(SPENT if i == 0 else CHARGED)
                      for i, name in enumerate(CARTRIDGE_MODELS)}
        self.fixtures = {'machine': MACHINE.seats['machine'], **CHARGER.seats}
        self.dwell = {name: Stable(0.35) for name in self.items}
        self.fault = None
        self.last = ''
        self.publisher = node.create_publisher(String, '/cycle/inventory',
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = node.create_timer(0.10, self.tick)

    def at(self, seat, state=None):
        return next((item for item in self.items.values()
                     if item.seat == seat and (state is None or item.state == state)), None)

    def start_process(self, name, item, now):
        if item.seat == 'machine' and item.state == CHARGED:
            interval = self.consume or self.estimated_consume
            label = 'consuming'
        elif item.seat in CHARGER.seats and item.state == SPENT:
            interval = self.recharge or self.estimated_recharge
            label = 'charging'
        else:
            return
        item.due = now + interval
        self.node.get_logger().info(f'{name} {label} at {item.seat} for {interval:.1f} sim s')

    def tick(self):
        if self.fault:
            return
        now = self.node.get_clock().now().nanoseconds / 1e9
        for name, item in self.items.items():
            if item.process:
                if item.process.poll() is None:
                    if time.monotonic() >= item.color_deadline:
                        self.fault = f'Gazebo color service blocked for {name}'
                        item.process.kill()
                    continue
                output, _ = item.process.communicate()
                if item.process.returncode != 0 or not re.search(r'\bdata:\s*true\b', output):
                    self.fault = f'Gazebo rejected color update for {name}: {output.strip()[:180]}'
                    return
                item.state = SPENT if item.state == CHARGED else CHARGED
                item.process, item.due = None, 0.0
                self.node.get_logger().info(f'{name} is now {item.state} in {item.seat}')

            body = self.feedback.get(name)
            if body is None:
                continue
            seat = next((key for key, fixture in self.fixtures.items()
                         if on_seat(body, fixture) and footprint(body, fixture)[1] <= 0.004), '')
            if seat != item.seat:
                item.seat, item.inserted, item.due = '', 0.0, 0.0
                sample = (seat, body.p)
                settled = self.dwell[name].update(
                    sample if seat else None, body.stamp,
                    lambda a, b: a[0] == b[0] and np.linalg.norm(a[1]-b[1]) < 0.0015)
                if settled:
                    item.seat, item.inserted = seat, now
                    self.start_process(name, item, now)
            else:
                self.dwell[name].update(None, body.stamp, None)
            if item.due and now >= item.due:
                next_state = SPENT if item.state == CHARGED else CHARGED
                try:
                    item.process = subprocess.Popen(material_command(name, next_state),
                                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                                    text=True)
                    item.color_deadline = time.monotonic() + 6.0
                except OSError as error:
                    self.fault = f'Cannot request Gazebo material update for {name}: {error}'
                    return
        document = json.dumps({name: {'state': item.state, 'seat': item.seat, 'due_sim_s': item.due}
                               for name, item in self.items.items()}, sort_keys=True)
        if document != self.last:
            self.publisher.publish(String(data=document))
            self.last = document

    def calibrate(self, item, arrived_at):
        """Use completed legs plus exchange time, sampled before any waiting."""
        if not item or not item.inserted:
            return
        duration = arrived_at - item.inserted
        if duration <= 5.0:
            return
        if item.seat == 'machine' and not self.consume:
            self.estimated_consume = min(600.0, max(5.0, duration - 3.0))
            self.node.get_logger().info(
                f'Install-to-return {duration:.1f} sim s. Next consumption {self.estimated_consume:.1f} sim s')
        elif item.seat in CHARGER.seats and not self.recharge:
            self.estimated_recharge = min(600.0, max(5.0, duration - 5.0))
            self.node.get_logger().info(
                f'Charge-slot-to-return {duration:.1f} sim s. Next charge {self.estimated_recharge:.1f} sim s')

    def stop(self):
        for item in self.items.values():
            if item.process:
                if item.process.poll() is None:
                    item.process.kill()
                item.process.communicate()
