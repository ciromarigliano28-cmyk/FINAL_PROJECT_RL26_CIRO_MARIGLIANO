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

# Flat, guide-free carrier deck covering the full 0.72 x 1.02 m tray.
BAY_FORWARD = 0.105
BAY_FLOOR = 0.61
BAY_DECK_LENGTH = 0.72
BAY_DECK_WIDTH = 1.02
BAY_HALF_X = 0.49   # Half-span along carrier Y (cartridge long axis).
BAY_HALF_Y = 0.34   # Half-span along carrier X (cartridge short axis).
DECK_FRICTION = 1.4

FIXTURE_RAIL_THICKNESS = 0.020
HANDLE_OFFSET = (0.0, -0.006658, 0.180)
FRONT_OFFSET = -0.118
FRONT_HEIGHT = 0.124
HALF_CART = (0.18, 0.13)
CARRY_HEIGHT = 1.135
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
    aim: tuple | None = None
    open_surface: bool = False
    basis: np.ndarray | None = field(default=None, compare=False, repr=False)

    @property
    def target_xy(self):
        return (self.x, self.y) if self.aim is None else self.aim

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
    park_seat: str

    @property
    def arm_frame(self):
        return f'{self.namespace}_link_0'

    @property
    def optical_frame(self):
        return f'{self.namespace}_overhead_optical'

    @property
    def camera(self):
        x, y, _, yaw = self.mount
        lateral_offset = 0.36 if self.name == 'machine' else 0.0
        dx, dy = rotate_xy(-0.36, lateral_offset, yaw)
        return x + dx, y + dy, 3.70, yaw

    @property
    def carrier_dock(self):
        x, y, _, yaw = self.mount
        dx, dy = rotate_xy(-0.30 - DOCK_STANDOFF + DOCK_FINAL_ADVANCE, 0.0, yaw)
        return x + dx, y + dy, yaw


# Open, guide-free buffer slab cantilevered beside the machine cabinet.
# Slab bottom is at z=0.67 m (6 cm above the carrier deck) and support leg sits
# at y>=0.75 m (clear of the docked carrier footprint y<=0.66 m).
BUFFER_CENTER = (2.89, 0.72)
BUFFER_SIZE = (0.40, 0.58)  # world X x world Y
BUFFER_TOP = 0.69
BUFFER_AIM = (2.94, 0.635)

MACHINE = Station(
    'machine', 'kuka_1', (3.50, 0.15, 0.70, 0.0),
    (1.15, 0.15, 0.0),
    {
        'machine': Seat(3.50, 0.88, 0.86, 0.0, 0.220, 0.170, 0.89),
        'buffer': Seat(BUFFER_CENTER[0], BUFFER_CENTER[1], BUFFER_TOP, math.pi / 2,
                       BUFFER_SIZE[1] / 2, BUFFER_SIZE[0] / 2, BUFFER_TOP,
                       aim=BUFFER_AIM, open_surface=True),
    },
    park_seat='machine',
)
CHARGER = Station(
    'charger', 'kuka_2', (-3.95, 0.15, 0.70, math.pi),
    (-2.58, 0.15, math.pi),
    {
        'slot_1': Seat(-3.95, -0.55, 0.86, math.pi, 0.232, 0.183, 0.89),
        'slot_2': Seat(-3.95, 0.85, 0.86, 0.0, 0.232, 0.183, 0.89),
    },
    park_seat='slot_2',
)
STATIONS = {station.name: station for station in (MACHINE, CHARGER)}


def carrier_seats(x, y, yaw):
    ax, ay = rotate_xy(BAY_FORWARD, 0.0, yaw)
    # Entire flat carrier deck is one open seat; preferred drop point is BAY_FORWARD ahead.
    return {
        'bay': Seat(x, y, BAY_FLOOR, wrap(yaw + math.pi / 2),
                    BAY_HALF_X, BAY_HALF_Y, BAY_FLOOR,
                    aim=(x + ax, y + ay), open_surface=True),
    }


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


def set_friction(collision, mu):
    old = collision.find('surface')
    if old is not None:
        collision.remove(old)
    ode = append(append(append(collision, 'surface'), 'friction'), 'ode')
    append(ode, 'mu', numbers((mu,)))
    append(ode, 'mu2', numbers((mu,)))


def box(link, name, xyz, size, color, glow=0.0, friction=None):
    for kind in ('collision', 'visual'):
        node = append(link, kind, name=f'{name}_{kind}')
        append(node, 'pose', numbers((*xyz, 0, 0, 0)))
        append(append(append(node, 'geometry'), 'box'), 'size', numbers(size))
        if kind == 'visual':
            material(node, color, glow)
            append(node, 'cast_shadows', 'false')
        elif friction is not None:
            set_friction(node, friction)


def make_buffer(world):
    model = append(world, 'model', name='machine_buffer')
    append(model, 'static', 'true')
    append(model, 'pose', f'{BUFFER_CENTER[0]:.6g} {BUFFER_CENTER[1]:.6g} 0 0 0 0')
    link = append(model, 'link', name='body')
    # Flat open top surface (z=0.67..0.69 m) with no guides.
    box(link, 'buffer_top', (0.0, 0.0, BUFFER_TOP - 0.01),
        (BUFFER_SIZE[0], BUFFER_SIZE[1], 0.02), BED_COLOR, friction=DECK_FRICTION)
    # Support column tucked at the northeast corner (world x=2.82..3.08, y=0.76..0.98).
    box(link, 'buffer_cabinet', (0.06, 0.15, (BUFFER_TOP - 0.02) / 2),
        (0.26, 0.22, BUFFER_TOP - 0.02), BED_COLOR)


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
        box(link, f'{name}_bed', (0, y, 0.85), (length + 2*rail, width + 2*rail, 0.02),
            BED_COLOR, friction=DECK_FRICTION)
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
    append(sensor, 'update_rate', '10')
    camera = append(sensor, 'camera')
    append(camera, 'horizontal_fov', '1.07')
    append(camera, 'camera_info_topic', f'/{station.namespace}/overhead/camera_info')
    image = append(camera, 'image')
    append(image, 'width', '640')
    append(image, 'height', '640')
    append(image, 'format', 'R8G8B8')
    clip = append(camera, 'clip')
    append(clip, 'near', '0.1')
    append(clip, 'far', '5.0')


def configure_simulation(world, physics_step=0.01, real_time_factor=2.5):
    old_physics = world.find('physics')
    if old_physics is not None:
        world.remove(old_physics)
    physics = xml.Element('physics', name='industrial_physics', type='ignored')
    append(physics, 'max_step_size', numbers((physics_step,)))
    append(physics, 'real_time_factor', numbers((real_time_factor,)))
    world.insert(0, physics)

    old_scene = world.find('scene')
    if old_scene is not None:
        world.remove(old_scene)
    scene = xml.Element('scene')
    append(scene, 'ambient', '0.52 0.54 0.56 1')
    append(scene, 'background', '0.16 0.18 0.20 1')
    append(scene, 'shadows', 'false')
    world.insert(1, scene)

    for light in world.findall('light'):
        shadow = light.find('cast_shadows')
        if shadow is None:
            append(light, 'cast_shadows', 'false')
        else:
            shadow.text = 'false'


def make_world(source, physics_step=0.01, real_time_factor=2.5):
    """Build the guide-free industrial world from the validated base scene."""
    tree = xml.parse(source)
    world = tree.getroot().find('world')
    configure_simulation(world, physics_step=physics_step, real_time_factor=real_time_factor)

    carrier = world.find("model[@name='carrier']")
    carrier.find('pose').text = numbers((*CARRIER_START[:2], 0, 0, 0, CARRIER_START[2]))
    carrier.remove(carrier.find("joint[@name='spare_mount']"))
    carrier.remove(carrier.find("link[@name='spare_filter']"))
    base = carrier.find("link[@name='base_link']")
    # Remove both old narrow guided bays completely.
    for prefix in ('spare', 'return'):
        for part in ('bed', 'left_lip', 'right_lip', 'stop'):
            for kind in ('collision', 'visual'):
                node = base.find(f"{kind}[@name='{prefix}_{part}_{kind}']")
                if node is not None:
                    base.remove(node)
    # Add one full-deck flat, guide-free, high-friction surface at z=0.61 m.
    box(base, 'flat_bed', (0.0, 0.0, BAY_FLOOR - 0.005),
        (BAY_DECK_LENGTH, BAY_DECK_WIDTH, 0.01), BED_COLOR, friction=DECK_FRICTION)

    # Render the dock camera only while dock_perception subscribes to it, at 8 Hz.
    dock_camera = base.find("sensor[@name='dock_camera']")
    if dock_camera is not None:
        always_on = dock_camera.find('always_on')
        if always_on is not None:
            always_on.text = 'false'
        rate = dock_camera.find('update_rate')
        if rate is not None:
            rate.text = '8'

    original_pedestal = world.find("model[@name='arm_pedestal']")
    pedestal = deepcopy(original_pedestal)
    pedestal.set('name', 'charging_pedestal')
    x, y, _, yaw = CHARGER.mount
    pedestal.find('pose').text = numbers((x, y, 0, 0, 0, yaw))
    world.append(pedestal)
    for name, station in (('home_bay', CHARGER), ('exchange_bay', MACHINE)):
        x, y, heading = station.carrier_dock
        world.find(f"model[@name='{name}']/pose").text = numbers((x, y, 0, 0, 0, heading))
    make_buffer(world)
    make_charger(world)
    for station in STATIONS.values():
        make_camera(world, station)

    machine_socket = world.find("model[@name='cartridge_station']/link")
    seat = MACHINE.seats['machine']
    rail = FIXTURE_RAIL_THICKNESS
    socket_seat_col = machine_socket.find("collision[@name='socket_seat_collision']")
    if socket_seat_col is not None:
        set_friction(socket_seat_col, DECK_FRICTION)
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
    base_col = spent.find("link/collision[@name='filter_base_collision']")
    if base_col is not None:
        set_friction(base_col, DECK_FRICTION)
    handle_col = spent.find("link/collision[@name='handle_grip_collision']")
    if handle_col is not None:
        set_friction(handle_col, 1.8)

    def paint(model, state):
        for item in model.findall('link/visual'):
            name = item.get('name')
            if name == STATE_VISUAL:
                material(item, STATE_COLORS[state], 0.20)
            elif name.startswith(('rear_face', 'left_frame', 'right_frame', 'filter_fin')):
                material(item, BED_COLOR if 'fin' not in name else (0.63, 0.66, 0.68))

    paint(spent, SPENT)
    bay_start = carrier_seats(*CARRIER_START)['bay']
    start_poses = (
        (*bay_start.target_xy, bay_start.z, bay_start.yaw),
        (CHARGER.seats['slot_1'].x, CHARGER.seats['slot_1'].y,
         CHARGER.seats['slot_1'].z, CHARGER.seats['slot_1'].yaw),
    )
    # All three units have the same physical geometry and mass as the tested
    # movable cartridge. Charge changes the paint, never the physics entity.
    for name, (px, py, pz, pyaw) in zip(CARTRIDGE_MODELS[1:], start_poses):
        model = deepcopy(spent)
        model.set('name', name)
        model.find('pose').text = numbers((px, py, pz, 0, 0, pyaw))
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
