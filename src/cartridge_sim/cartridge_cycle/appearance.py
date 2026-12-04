"""Factory finishes for the generated two-station world."""

import math

from cartridge_cycle.layout import CARTRIDGE_MODELS, STATIONS, append, material, numbers


BLACK = (0.055, 0.061, 0.063)
GRAPHITE = (0.145, 0.165, 0.171)
PANEL = (0.32, 0.365, 0.375)
STEEL = (0.51, 0.55, 0.56)
LIGHT = (0.68, 0.72, 0.707)
YELLOW = (0.79, 0.75, 0.30)
BRASS = (0.54, 0.51, 0.39)
FRONT = (math.pi/2, 0, 0)  # Face -Y with the top edge up.
EAST_FACE = (math.pi/2, 0, math.pi/2)


def visual(link, name, pos, rotation):
    node = append(link, 'visual', name=name)
    append(node, 'pose', numbers((*pos, *rotation)))
    append(node, 'cast_shadows', 'false')
    return node


def cuboid(link, name, pos, size, color, rotation=(0, 0, 0)):
    node = visual(link, name, pos, rotation)
    shape = append(append(node, 'geometry'), 'box')
    append(shape, 'size', numbers(size))
    material(node, color)


def cylinder(link, name, pos, radius, length, color, rotation=(0, 0, 0)):
    node = visual(link, name, pos, rotation)
    shape = append(append(node, 'geometry'), 'cylinder')
    append(shape, 'radius', radius)
    append(shape, 'length', length)
    material(node, color)


def graphic(link, name, pos, size, artwork, rotation=(0, 0, 0)):
    node = visual(link, name, pos, rotation)
    shape = append(append(node, 'geometry'), 'plane')
    append(shape, 'normal', '0 0 1')
    append(shape, 'size', numbers(size))
    material(node, (1.0, 1.0, 1.0))
    pbr = append(append(node.find('material'), 'pbr'), 'metal')
    append(pbr, 'albedo_map', str(artwork.resolve(strict=True)))
    append(pbr, 'roughness', '0.78')
    append(pbr, 'metalness', '0.0')


def paint(link, finishes):
    for name, color in finishes.items():
        material(link.find(f"visual[@name='{name}']"), color)


def perimeter(world, assets):
    floor = world.find("model[@name='floor']/link")
    paint(floor, {'visual': PANEL})
    graphic(floor, 'epoxy_floor', (0, 0, .101), (10, 7), assets/'floor.png')

    for name in ('north_wall', 'south_wall', 'east_wall', 'west_wall'):
        link = world.find(f"model[@name='{name}']/link")
        thickness = (9.90, .102) if name in ('north_wall', 'south_wall') else (.102, 6.80)
        paint(link, {'visual': PANEL})
        cuboid(link, 'wall_coping', (0, 0, .60), (*thickness, .036), GRAPHITE)
        cuboid(link, 'wall_kickplate', (0, 0, -.52), (*thickness, .15), GRAPHITE)

    # The back wall gives the cell a workshop backdrop while the low walls
    # leave both arms and the carrier visible from the front of the room.
    back = world.find("model[@name='north_wall']/link")
    cuboid(back, 'steel_cladding', (0, .018, 1.31), (9.90, .082, 1.40), LIGHT)
    for i in range(-20, 21):
        cuboid(back, f'cladding_rib_{i+20}', (i*.24, -.028, 1.31),
               (.024, .024, 1.38), STEEL)
    for i, x in enumerate((-4.80, -2.08, 1.95, 4.80)):
        cuboid(back, f'structural_post_{i}', (x, -.049, 1.27), (.090, .085, 1.48), GRAPHITE)
    cuboid(back, 'header', (0, -.016, 2.02), (9.90, .14, .11), GRAPHITE)
    cuboid(back, 'service_conduit', (0, -.061, .74), (9.72, .040, .043), GRAPHITE)
    for label, x, width in (('charging', -3.46, 1.66), ('line', -.06, 3.37), ('exchange', 3.38, 1.66)):
        height = width/3
        cuboid(back, f'{label}_sign_mount', (x, -.097, 1.34), (width, .050, height), BLACK)
        graphic(back, f'{label}_sign', (x, -.123, 1.34), (width, height), assets/f'{label}.png', FRONT)

    for station in STATIONS.values():
        x, y, z, _ = station.camera
        # The cable boom sits above the downward-facing camera's optical centre.
        cuboid(back, f'{station.namespace}_camera_upright', (x, -.040, 2.63),
               (.084, .092, 1.30), GRAPHITE)
        cuboid(back, f'{station.namespace}_camera_boom', (x, (y-3.45)/2, z-.44),
               (.075, 3.45-y, .075), GRAPHITE)
        housing = world.find(f"model[@name='{station.namespace}_overhead']/link")
        paint(housing, {'body': GRAPHITE})
        cuboid(housing, 'mounting_bracket', (0, 0, .114), (.055, .066, .114), PANEL)
        cylinder(housing, 'lens_shroud', (0, 0, .014), .036, .012, BLACK)


def diagnostic_island(world, assets):
    bench = world.find("model[@name='storage_island']/link")
    paint(bench, {'lower_shelf_visual': GRAPHITE, 'worktop_visual': STEEL,
                  **{f'leg_{i}_visual': GRAPHITE for i in range(1, 5)}})
    cuboid(bench, 'drawer_case', (.32, -.26, .46), (.78, 1.54, .45), GRAPHITE)
    for i, z in enumerate((.325, .456, .587)):
        cuboid(bench, f'drawer_front_{i}', (.32, -1.034, z), (.73, .019, .114), PANEL)
        cuboid(bench, f'drawer_pull_{i}', (.32, -1.052, z+.021), (.29, .024, .021), STEEL)
    cuboid(bench, 'equipment_case', (-.47, -.30, .395), (.48, 1.30, .33), LIGHT)
    cuboid(bench, 'case_end', (-.47, -.958, .39), (.42, .016, .26), PANEL)
    cuboid(bench, 'edge_insert', (0, -1.202, .866), (1.51, .006, .025), YELLOW)

    # An insulated open fixture exposes the cell tops and interconnects.
    cuboid(bench, 'fixture_base', (0, -.57, .932), (1.18, .87, .063), GRAPHITE)
    for side in (-1, 1):
        cuboid(bench, f'fixture_side_{side}', (side*.553, -.57, 1.014), (.073, .83, .135), PANEL)
        cuboid(bench, f'fixture_end_{side}', (0, -.57+side*.404, 1.014), (1.10, .057, .135), PANEL)
    for row, y in enumerate((-.735, -.405)):
        for col, x in enumerate((-.336, -.112, .112, .336)):
            cell = f'test_cell_{row}_{col}'
            cylinder(bench, cell, (x, y, 1.058), .076, .195, STEEL)
            cylinder(bench, f'{cell}_insulator', (x, y, 1.162), .058, .014, BLACK)
            cylinder(bench, f'{cell}_terminal', (x, y, 1.174), .021, .015, BRASS)
        cuboid(bench, f'bus_bar_{row}', (0, y, 1.186), (.71, .030, .011), BRASS)

    cuboid(bench, 'tester_enclosure', (.37, .54, 1.128), (.70, .61, .45), GRAPHITE)
    cuboid(bench, 'tester_bezel', (.37, .228, 1.162), (.66, .025, .396), BLACK)
    graphic(bench, 'tester_display', (.37, .214, 1.162), (.618, .360), assets/'diagnostics.png', FRONT)
    cuboid(bench, 'load_bank', (-.47, .62, 1.09), (.51, .62, .374), PANEL)
    cuboid(bench, 'load_bank_grille', (-.47, .306, 1.09), (.44, .013, .28), BLACK)
    for i in range(6):
        cuboid(bench, f'load_bank_louvre_{i}', (-.47, .290, .985+i*.038), (.400, .022, .016), STEEL)
    cuboid(bench, 'load_bank_handle', (-.47, .62, 1.301), (.21, .061, .048), GRAPHITE)


def stations(world, assets):
    machine = world.find("model[@name='cartridge_station']/link")
    paint(machine, {'cabinet_visual': PANEL, 'service_door_visual': LIGHT,
                    'service_door_seal_visual': GRAPHITE, 'worktop_visual': STEEL,
                    'recessed_plinth_visual': BLACK, 'upper_gasket_visual': GRAPHITE,
                    'flush_pull_recess_visual': GRAPHITE, 'vent_panel_visual': GRAPHITE})
    graphic(machine, 'machine_plate', (0, -.744, .417), (.475, .1583), assets/'exchange.png', FRONT)
    cuboid(machine, 'machine_control_strip', (0, -.740, .693), (.394, .021, .061), GRAPHITE)
    for i, x in enumerate((-.139, -.102, -.065)):
        cylinder(machine, f'machine_control_{i}', (x, -.756, .693), .009, .014, LIGHT, FRONT)
    cylinder(machine, 'machine_stop_button', (.136, -.759, .693), .020, .021, (.53, .25, .24), FRONT)

    buffer_link = world.find("model[@name='machine_buffer']/link")
    if buffer_link is not None:
        paint(buffer_link, {'buffer_top_visual': STEEL, 'buffer_cabinet_visual': PANEL})

    charger = world.find("model[@name='charging_station']/link")
    for i, y in enumerate((-.70, .70), 1):
        slot = f'slot_{i}'
        paint(charger, {f'{slot}_cabinet_visual': PANEL, f'{slot}_bed_visual': STEEL,
                        f'{slot}_end_0_visual': GRAPHITE, f'{slot}_end_1_visual': GRAPHITE})
        cuboid(charger, f'{slot}_access_panel', (.232, y, .411), (.010, .301, .545), LIGHT)
        graphic(charger, f'{slot}_plate', (.238, y, .574), (.271, .0903), assets/f'{slot}.png', EAST_FACE)
        cuboid(charger, f'{slot}_footing', (.000, y, .079), (.462, .372, .079), GRAPHITE)
        cuboid(charger, f'{slot}_vent', (.238, y, .345), (.010, .252, .156), GRAPHITE)
        for k in range(4):
            cuboid(charger, f'{slot}_vent_louvre_{k}', (.248, y, .296+k*.032), (.017, .224, .011), STEEL)
        cuboid(charger, f'{slot}_recessed_pull', (.241, y, .457), (.014, .104, .026), BLACK)

    for name in ('arm_pedestal', 'charging_pedestal'):
        arm = world.find(f"model[@name='{name}']/link")
        # The blue docking plate and its two asymmetric ribs keep their stock finish.
        paint(arm, {'foot_visual': GRAPHITE, 'column_visual': PANEL, 'mounting_plate_visual': STEEL})
        for i in range(8):
            angle = i*math.pi/4
            cylinder(arm, f'anchor_bolt_{i}', (.30*math.cos(angle), .30*math.sin(angle), .127),
                     .016, .014, STEEL)


def vehicles(world, assets):
    base = world.find("model[@name='carrier']/link[@name='base_link']")
    paint(base, {'cart_chassis_visual': PANEL, 'tray_support_visual': GRAPHITE,
                 'tray_deck_visual': GRAPHITE, 'flat_bed_visual': STEEL,
                 'lidar_housing': BLACK})
    for side in (-1, 1):
        cuboid(base, f'side_panel_{side}', (.018, side*.482, .156), (.460, .010, .099), GRAPHITE)
        graphic(base, f'carrier_plate_{side}', (.018, side*.488, .157), (.275, .0917),
                assets/'carrier.png', FRONT if side < 0 else (math.pi/2, 0, math.pi))
        cuboid(base, f'tray_fascia_{side}', (0, side*.51, .574), (.65, .004, .018), STEEL)
    # Subtle placement zone corner border on the flat guide-free deck.
    cuboid(base, 'deck_pad_visual', (.105, 0.0, .6105), (.32, .44, .001), GRAPHITE)

    for name in CARTRIDGE_MODELS:
        pack = world.find(f"model[@name='{name}']/link")
        # Preserve the exposed status face, handle and the envelope used by the arm.
        paint(pack, {'filter_base_visual': BLACK, 'rear_face_visual': PANEL,
                     'left_frame_visual': PANEL, 'right_frame_visual': PANEL})
        cuboid(pack, 'insulated_cover', (0, .010, .114), (.292, .182, .016), GRAPHITE)
        for side in (-1, 1):
            cuboid(pack, f'case_shoulder_{side}', (side*.159, .008, .112), (.029, .190, .010), STEEL)
            cuboid(pack, f'terminal_recess_{side}', (side*.108, .060, .122), (.049, .035, .006), BLACK)
            cuboid(pack, f'terminal_{side}', (side*.108, .060, .127), (.022, .020, .008), BRASS)
            for end, y in (('front', -.067), ('rear', .078)):
                cylinder(pack, f'{end}_cover_fastener_{side}', (side*.141, y, .122), .0045, .003, STEEL)
        graphic(pack, 'battery_nameplate', (0, .057, .123), (.132, .0495), assets/'pack.png')


def style_workshop(world, assets):
    """Apply finishes and non-colliding decor, keeping the perception targets intact."""
    perimeter(world, assets)
    diagnostic_island(world, assets)
    stations(world, assets)
    vehicles(world, assets)
