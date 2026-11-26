"""ID colours of the seven LangRobot robots (Gazebo roof marker, RViz labels and trails)."""

ID_COLORS = {
    'leader': (0.90, 0.10, 0.10),       # red
    'follower_1': (0.10, 0.35, 1.00),   # blue
    'follower_2': (0.10, 0.80, 0.20),   # green
    'follower_3': (1.00, 0.85, 0.00),   # yellow
    'follower_4': (0.00, 0.85, 0.85),   # cyan
    'follower_5': (0.85, 0.20, 0.85),   # magenta
    'follower_6': (1.00, 0.50, 0.00),   # orange
}


def id_color(name):
    return ID_COLORS.get(name, (0.8, 0.8, 0.8))


def rgba_string(name):
    r, g, b = id_color(name)
    return f'{r} {g} {b} 1'
