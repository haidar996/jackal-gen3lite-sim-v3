ROOM_X = 12.0
ROOM_Y = 8.0
ROOM_H = 4.0
WALL = 0.2

GREY = (0.62, 0.64, 0.66, 1.0)
LIGHT = (0.85, 0.85, 0.82, 1.0)
CABINET = (0.25, 0.42, 0.55, 1.0)
RED = (0.7, 0.15, 0.12, 1.0)
YELLOW = (0.9, 0.75, 0.1, 1.0)
DARK = (0.2, 0.2, 0.22, 1.0)
GREEN = (0.1, 0.6, 0.25, 1.0)


def box(name, x, y, z, sx, sy, sz, color, solid=True):
    return {'name': name, 'pos': (x, y, z), 'size': (sx, sy, sz), 'color': color, 'solid': solid}


def build_items():
    half_y = ROOM_Y / 2
    half_x = ROOM_X / 2
    items = [
        box('floor', 0, 0, -0.05, ROOM_X, ROOM_Y, 0.1, GREY),
        box('wall_north', 0, half_y, ROOM_H / 2, ROOM_X + WALL, WALL, ROOM_H, LIGHT),
        box('wall_south', 0, -half_y, ROOM_H / 2, ROOM_X + WALL, WALL, ROOM_H, LIGHT),
        box('wall_east', half_x, 0, ROOM_H / 2, WALL, ROOM_Y, ROOM_H, LIGHT),
        box('wall_west', -half_x, 0, ROOM_H / 2, WALL, ROOM_Y, ROOM_H, LIGHT),
        box('door_leaf', half_x - 0.12, -2.5, 1.05, 0.04, 1.2, 2.1, DARK, False),
        box('door_sign', half_x - 0.12, -2.5, 2.35, 0.04, 0.5, 0.25, GREEN, False),
        box('cable_trench', 0, half_y - 2.3, 0.005, ROOM_X - 3.0, 0.5, 0.01, DARK, False),
    ]
    for i in range(8):
        x = -4.2 + i * 0.85
        y = half_y - 0.1 - 0.65
        items.append(box('switchgear_%d' % i, x, y, 1.05, 0.8, 1.3, 2.1, CABINET))
        items.append(box('switchgear_door_%d' % i, x, y - 0.66, 1.0, 0.64, 0.02, 1.5, DARK, False))
        items.append(box('switchgear_relay_%d' % i, x, y - 0.66, 1.85, 0.5, 0.02, 0.3, GREY, False))
        items.append(box('switchgear_label_%d' % i, x, y - 0.66, 0.2, 0.5, 0.02, 0.1, YELLOW, False))
    items.append(box('rmu', 3.3, half_y - 0.9, 0.85, 1.2, 1.4, 1.7, CABINET))
    items.append(box('transformer', 4.9, half_y - 1.25, 1.1, 1.8, 1.8, 2.2, RED))
    items.append(box('transformer_fence_front', 4.9, half_y - 2.3, 0.6, 2.2, 0.04, 1.2, YELLOW, False))
    items.append(box('lv_board_a', -half_x + 0.5, -1.6, 1.0, 0.8, 1.4, 2.0, CABINET))
    items.append(box('lv_board_b', -half_x + 0.5, 0.0, 1.0, 0.8, 1.4, 2.0, CABINET))
    items.append(box('control_panel', -half_x + 0.5, 1.6, 1.0, 0.6, 1.0, 2.0, GREY))
    items.append(box('battery_rack_a', half_x - 0.6, 0.5, 0.6, 0.7, 1.6, 1.2, DARK))
    items.append(box('battery_rack_b', half_x - 0.6, 2.3, 0.6, 0.7, 1.6, 1.2, DARK))
    items.append(box('cable_tray', 0, half_y - 0.5, 2.7, ROOM_X - 1.0, 0.4, 0.08, YELLOW))
    items.append(box('fixture_a', -3.0, 0, ROOM_H - 0.1, 1.2, 0.2, 0.08, LIGHT, False))
    items.append(box('fixture_b', 3.0, 0, ROOM_H - 0.1, 1.2, 0.2, 0.08, LIGHT, False))
    items.append(box('aisle_line_north', 0, half_y - 2.9, 0.005, ROOM_X - 2.0, 0.08, 0.01, YELLOW, False))
    items.append(box('aisle_line_south', 0, -half_y + 1.0, 0.005, ROOM_X - 2.0, 0.08, 0.01, YELLOW, False))
    return items
