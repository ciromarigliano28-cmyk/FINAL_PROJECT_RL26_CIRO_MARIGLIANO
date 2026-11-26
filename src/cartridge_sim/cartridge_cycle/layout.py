"""Industrial workshop geometry, measured in metres in the Gazebo world."""

from copy import deepcopy
from dataclasses import dataclass, field
import math
from pathlib import Path
import xml.etree.ElementTree as xml

import numpy as np


CARTRIDGE_MODELS = ('spent_filter', 'spare_filter', 'charger_filter')
STATE_VISUAL = 'front_face_visual'
CHARGED = 'charged'
SPENT = 'spent'
STATE_COLORS = {CHARGED: (0.025, 0.66, 0.92), SPENT: (0.98, 0.29, 0.025)}
GUIDE_COLOR = (0.72, 0.05, 0.64)
BED_COLOR = (0.19, 0.22, 0.23)
CARRIER_START = (-3.0, 0.15, 0.0)
BAY_FORWARD = 0.105
BAY_FLOOR = 0.61
BAY_LIP = 0.65
BAY_LATERAL = {'bay_a': -0.24, 'bay_b': 0.24}
BAY_RAIL_OFFSET = 0.218
BAY_RAIL_THICKNESS = 0.025
BAY_HALF_WIDTH = BAY_RAIL_OFFSET - BAY_RAIL_THICKNESS / 2
BAY_RAIL_Y = tuple(center + sign * BAY_RAIL_OFFSET
                   for center in BAY_LATERAL.values() for sign in (-1, 1))
FIXTURE_RAIL_THICKNESS = 0.020
HANDLE_OFFSET = (0.0, -0.006658, 0.180)
FRONT_OFFSET = -0.118
FRONT_HEIGHT = 0.124
HALF_CART = (0.18, 0.13)
CARRY_HEIGHT = 1.12
DOCK_STANDOFF = 0.66
DOCK_FINAL_ADVANCE = 0.20


def rotate_xy(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c*x - s*y, s*x + c*y


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def cartridge_body_link(model):
    return f'{model}_body'


@dataclass(frozen=True)
class Seat:
    x: float
    y: float
    z: float
    yaw: float
    half_x: float
    half_y: float
    lip: float
    basis: np.ndarray | None = field(default=None, compare=False, repr=False)

    def local(self, x, y):
        return rotate_xy(x - self.x, y - self.y, -self.yaw)

    def point(self, x, y):
        dx, dy = rotate_xy(x, y, self.yaw)
        return self.x + dx, self.y + dy


@dataclass(frozen=True)
class Station:
    name: str
    namespace: str
    mount: tuple
    approach: tuple
    seats: dict

    @property
    def arm_frame(self):
        return f'{self.namespace}_link_0'

    @property
    def optical_frame(self):
        return f'{self.namespace}_overhead_optical'

    @property
    def camera(self):
        x, y, _, yaw = self.mount
        lateral_offset = 0.44 if self.name == 'machine' else 0.0
        dx, dy = rotate_xy(-0.36, lateral_offset, yaw)
        # Limit occlusion of the far guide by a seated cartridge.
        return x + dx, y + dy, 3.70, yaw

    @property
    def carrier_dock(self):
        x, y, _, yaw = self.mount
        dx, dy = rotate_xy(-0.30 - DOCK_STANDOFF + DOCK_FINAL_ADVANCE, 0.0, yaw)
        return x + dx, y + dy, yaw


MACHINE = Station('machine', 'kuka_1', (3.50, 0.15, 0.70, 0.0),
                  (1.15, 0.15, 0.0),
                  {'machine': Seat(3.50, 0.88, 0.86, 0.0, 0.205, 0.155, 0.89)})
CHARGER = Station('charger', 'kuka_2', (-3.95, 0.15, 0.70, math.pi),
                  (-2.58, 0.15, math.pi),
                  {'slot_1': Seat(-3.95, -0.55, 0.86, math.pi, 0.217, 0.168, 0.89),
                   'slot_2': Seat(-3.95, 0.85, 0.86, 0.0, 0.217, 0.168, 0.89)})
STATIONS = {station.name: station for station in (MACHINE, CHARGER)}


def carrier_seats(x, y, yaw):
    seats = {}
    for name, lateral in BAY_LATERAL.items():
        dx, dy = rotate_xy(BAY_FORWARD, lateral, yaw)
        # Cartridge long axis is across the direction of travel.
        seats[name] = Seat(x + dx, y + dy, BAY_FLOOR, wrap(yaw + math.pi/2),
                           BAY_HALF_WIDTH, 0.174, BAY_LIP)
    return seats


def numbers(values):
    return ' '.join(f'{value:.10g}' for value in values)


def append(parent, tag, value=None, **attrs):
    node = xml.SubElement(parent, tag, attrs)
    node.text = None if value is None else str(value)
    return node


def material(visual, color, glow=0.0):
    old = visual.find('material')
    if old is not None:
        visual.remove(old)
    node = append(visual, 'material')
    rgba = numbers((*color, 1.0))
    append(node, 'ambient', rgba)
    append(node, 'diffuse', rgba)
    if glow:
        append(node, 'emissive', numbers(tuple(glow*c for c in color) + (1.0,)))


def box(link, name, xyz, size, color, glow=0.0):
    for kind in ('collision', 'visual'):
        node = append(link, kind, name=f'{name}_{kind}')
        append(node, 'pose', numbers((*xyz, 0, 0, 0)))
        append(append(append(node, 'geometry'), 'box'), 'size', numbers(size))
        if kind == 'visual':
            material(node, color, glow)


def make_charger(world):
    model = append(world, 'model', name='charging_station')
    append(model, 'static', 'true')
    append(model, 'pose', '-3.95 0.15 0 0 0 0')
    link = append(model, 'link', name='body')
    # Put the charger pockets on opposite sides of the pedestal so a
    # loaded arm never travels directly over the other cartridge.
    rail = FIXTURE_RAIL_THICKNESS
    for name, seat in CHARGER.seats.items():
        y = seat.y - CHARGER.mount[1]
        length, width = 2 * seat.half_x, 2 * seat.half_y
        box(link, f'{name}_cabinet', (0, y, 0.42), (0.46, 0.37, 0.84), BED_COLOR)
        box(link, f'{name}_bed', (0, y, 0.85), (length + 2*rail, width + 2*rail, 0.02), BED_COLOR)
        for j, sign in enumerate((-1, 1)):
            box(link, f'{name}_end_{j}', (sign * (seat.half_x + rail/2), y, 0.875),
                (rail, width + 2*rail, 0.03), BED_COLOR)
            box(link, f'{name}_side_{j}', (0, y + sign * (seat.half_y + rail/2), 0.875),
                (length, rail, 0.03), GUIDE_COLOR, 0.20)


def make_camera(world, station):
    x, y, z, yaw = station.camera
    model = append(world, 'model', name=f'{station.namespace}_overhead')
    append(model, 'static', 'true')
    append(model, 'pose', numbers((x, y, z, 0, 0, yaw)))
    link = append(model, 'link', name='housing')
    housing = append(link, 'visual', name='body')
    append(housing, 'pose', '0 0 .04 0 0 0')
    append(append(append(housing, 'geometry'), 'box'), 'size', '0.14 0.10 0.06')
    material(housing, (0.13, 0.17, 0.24))
    sensor = append(link, 'sensor', name='overhead', type='camera')
    append(sensor, 'pose', numbers((0, 0, 0, 0, math.pi/2, 0)))
    append(sensor, 'topic', f'/{station.namespace}/overhead/image_raw')
    append(sensor, 'always_on', 'false')
    append(sensor, 'update_rate', '5')
    camera = append(sensor, 'camera')
    append(camera, 'horizontal_fov', '1.07')
    append(camera, 'camera_info_topic', f'/{station.namespace}/overhead/camera_info')
    image = append(camera, 'image')
    append(image, 'width', '960')
    append(image, 'height', '960')
    append(image, 'format', 'R8G8B8')
    clip = append(camera, 'clip')
    append(clip, 'near', '0.1')
    append(clip, 'far', '5.0')


def make_world(source):
    """Build a separate world from the validated scene without changing its trial."""
    tree = xml.parse(source)
    world = tree.getroot().find('world')
    carrier = world.find("model[@name='carrier']")
    carrier.find('pose').text = numbers((*CARRIER_START[:2], 0, 0, 0, CARRIER_START[2]))
    carrier.remove(carrier.find("joint[@name='spare_mount']"))
    carrier.remove(carrier.find("link[@name='spare_filter']"))
    base = carrier.find("link[@name='base_link']")
    for prefix, center in (('spare', -0.24), ('return', 0.24)):
        for kind in ('collision', 'visual'):
            bed = base.find(f"{kind}[@name='{prefix}_bed_{kind}']")
            bed_size = bed.find('geometry/box/size')
            length, width, height = map(float, bed_size.text.split())
            bed_size.text = numbers((length, max(width, 2*BAY_RAIL_OFFSET + BAY_RAIL_THICKNESS), height))
            if kind == 'visual':
                material(bed, BED_COLOR)
            for part, side in (('left_lip', -1), ('right_lip', 1)):
                rail = base.find(f"{kind}[@name='{prefix}_{part}_{kind}']")
                rail.find('pose').text = numbers((0, center + side*BAY_RAIL_OFFSET, 0.63, 0, 0, 0))
                if kind == 'visual':
                    material(rail, GUIDE_COLOR, 0.20)
            base.remove(base.find(f"{kind}[@name='{prefix}_stop_{kind}']"))
        for suffix, x in (('front', 0.290), ('rear', -0.080)):
            box(base, f'{prefix}_{suffix}_stop', (x, center, 0.63),
                (0.022, 2*BAY_HALF_WIDTH, 0.040), BED_COLOR)

    original_pedestal = world.find("model[@name='arm_pedestal']")
    pedestal = deepcopy(original_pedestal)
    pedestal.set('name', 'charging_pedestal')
    x, y, _, yaw = CHARGER.mount
    pedestal.find('pose').text = numbers((x, y, 0, 0, 0, yaw))
    world.append(pedestal)
    for name, station in (('home_bay', CHARGER), ('exchange_bay', MACHINE)):
        x, y, heading = station.carrier_dock
        world.find(f"model[@name='{name}']/pose").text = numbers((x, y, 0, 0, 0, heading))
    make_charger(world)
    for station in STATIONS.values():
        make_camera(world, station)
    machine_socket = world.find("model[@name='cartridge_station']/link")
    seat = MACHINE.seats['machine']
    rail = FIXTURE_RAIL_THICKNESS
    for kind in ('collision', 'visual'):
        floor_pose = machine_socket.findtext(f"{kind}[@name='socket_seat_{kind}']/pose")
        x, y = map(float, floor_pose.split()[:2])
        for part, sign in (('left', -1), ('right', 1)):
            guide = machine_socket.find(f"{kind}[@name='socket_{part}_{kind}']")
            guide.find('pose').text = numbers((x + sign * (seat.half_x + rail/2), y, 0.875, 0, 0, 0))
        for part, sign in (('front', -1), ('back', 1)):
            guide = machine_socket.find(f"{kind}[@name='socket_{part}_{kind}']")
            guide.find('pose').text = numbers((x, y + sign * (seat.half_y + rail/2), 0.875, 0, 0, 0))
            guide.find('geometry/box/size').text = numbers((2*seat.half_x, rail, 0.03))
            if kind == 'visual':
                material(guide, GUIDE_COLOR, 0.20)

    spent = world.find("model[@name='spent_filter']")
    for item in list(spent.findall('link/sensor')):
        spent.find('link').remove(item)
    def paint(model, state):
        for item in model.findall('link/visual'):
            name = item.get('name')
            if name == STATE_VISUAL:
                material(item, STATE_COLORS[state], 0.20)
            elif name.startswith(('rear_face', 'left_frame', 'right_frame', 'filter_fin')):
                material(item, BED_COLOR if 'fin' not in name else (0.63, 0.66, 0.68))
    paint(spent, SPENT)
    start_poses = (
        carrier_seats(*CARRIER_START)['bay_a'],
        CHARGER.seats['slot_1'],
    )
    # All three units have the same physical geometry and mass as the tested
    # movable cartridge. Charge changes the paint, never the physics entity.
    for name, seat in zip(CARTRIDGE_MODELS[1:], start_poses):
        model = deepcopy(spent)
        model.set('name', name)
        model.find('pose').text = numbers((seat.x, seat.y, seat.z, 0, 0, seat.yaw))
        paint(model, CHARGED)
        world.append(model)
    for name in CARTRIDGE_MODELS:
        world.find(f"model[@name='{name}']/link").set('name', cartridge_body_link(name))
    return tree


def write_collision_map(tree, directory):
    """Rasterize the static collision geometry at the carrier laser height."""
    resolution = 0.04
    x_min, y_min = -5.10, -3.60
    ix = x_min + (np.arange(255) + 0.5)*resolution
    iy = y_min + (np.arange(180) + 0.5)*resolution
    xx, yy = np.meshgrid(ix, iy)
    occupied = np.zeros(xx.shape, dtype=bool)
    for model in tree.getroot().findall('world/model'):
        if model.findtext('static') != 'true':
            continue
        mx, my, mz, _, _, heading = map(float, model.findtext('pose', '0 0 0 0 0 0').split())
        u, v = rotate_xy(xx - mx, yy - my, -heading)
        for collision in model.findall('link/collision'):
            x, y, z, _, _, yaw = map(float, collision.findtext('pose', '0 0 0 0 0 0').split())
            size = collision.findtext('geometry/box/size')
            if size:
                w, h, depth = map(float, size.split())
                if abs(mz + z - 0.82) <= depth / 2:
                    local_x, local_y = rotate_xy(u - x, v - y, -yaw)
                    occupied |= (abs(local_x) <= w/2) & (abs(local_y) <= h/2)
            cyl = collision.find('geometry/cylinder')
            if cyl is not None and abs(mz + z - 0.82) <= float(cyl.findtext('length'))/2:
                occupied |= (u - x)**2 + (v - y)**2 <= float(cyl.findtext('radius'))**2
    # Outside the workshop keep the map occupied.
    occupied |= (abs(xx) >= 4.95) | (abs(yy) >= 3.45)
    image = np.where(occupied[::-1], 0, 254).astype(np.uint8)
    directory = Path(directory)
    (directory / 'industrial.pgm').write_bytes(
        f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode() + image.tobytes())
    path = directory / 'industrial.yaml'
    path.write_text(f'image: industrial.pgm\nmode: trinary\nresolution: {resolution}\n'
                    f'origin: [{x_min}, {y_min}, 0.0]\nnegate: 0\n'
                    'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return path
