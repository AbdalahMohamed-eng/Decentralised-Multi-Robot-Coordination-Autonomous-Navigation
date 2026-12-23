"""Guided questions: ./langrobot without arguments. Enter keeps the value in brackets; a wrong answer is asked again."""
from langrobot_formation import assembly_params as ap

from langrobot_cli.config import DIRECTIONS, WORLDS, ConfigError, RunConfig

TASKS = {'explore': 'the team maps a hall together (sector division)',
         'assemble': 'scattered robots drive into a formation',
         'follow': 'a leader drives, followers without LiDAR follow'}


def one(question, default, check, read=input, say=print):
    while True:
        text = read(f'{question} [{default}]: ').strip() or str(default)
        try:
            return check(text)
        except (ConfigError, ap.ParameterError, ValueError) as ex:
            say(f'  {ex}')


def pick(question, table, default, read=input, say=print):
    """One key of table; the number or the name may be typed."""
    say(question)
    keys = list(table)
    for i, k in enumerate(keys, 1):
        say(f'  {i}  {k:<14} {table[k]}')

    def check(t):
        t = t.lower()
        if t.isdigit() and 1 <= int(t) <= len(keys):
            return keys[int(t) - 1]
        if t in table:
            return t
        raise ValueError(f'{t!r} is not in the list: type a number from 1 to {len(keys)} or a name')
    return one('  your choice', default, check, read, say)


def whole(lo, hi):
    def check(t):
        if not t.isdigit() or not lo <= int(t) <= hi:
            raise ValueError(f'type a whole number from {lo} to {hi}')
        return int(t)
    return check


def metres(t):
    v = float(t.lower().removesuffix('m').replace(',', '.'))
    if not ap.MIN_SPACING_M <= v <= ap.MAX_SPACING_M:
        raise ValueError(f'type a distance from {ap.MIN_SPACING_M:g} to {ap.MAX_SPACING_M:g} metres')
    return v


def formations(robots):
    text = {'column': 'one behind the other', 'row': 'side by side', 'two_teams': 'two short columns, one behind the other',
            'double_column': 'two columns side by side', 'v': 'a V with the leader in front', 'wedge': 'a filled triangle', 'circle': 'a ring',
            'diamond': 'a rhombus', 'cross': 'a cross'}
    return {f: text[f] for f in ap.FORMATIONS if robots in ap.SUPPORTED_ROBOTS[f][0]}


def yes(t):
    if t.lower() in ('y', 'yes'):
        return True
    if t.lower() in ('n', 'no'):
        return False
    raise ValueError('type y or n')


def run(read=input, say=print):
    """(task, RunConfig)."""
    task = pick('What should the robots do?', TASKS, 'explore', read, say)
    if task == 'follow':
        return task, RunConfig(watch=one('Open Gazebo and RViz? (y/n)', 'y', yes, read, say))
    n = one(f'How many robots? {ap.MIN_ROBOTS} to {ap.MAX_ROBOTS}', ap.DEFAULT_ROBOTS, whole(ap.MIN_ROBOTS, ap.MAX_ROBOTS), read, say)
    d = one(f'Distance between the robots in metres? {ap.MIN_SPACING_M:g} to {ap.MAX_SPACING_M:g}', ap.DEFAULT_SPACING_M, metres, read, say)
    f = pick('Which formation?', formations(n), 'column', read, say)
    world, way = 'warehouse', 'auto'
    if task == 'explore':
        world = pick('Which world?', {k: f'{w.size}, {w.text}' for k, w in WORLDS.items()}, 'warehouse', read, say)
        way = pick('How should the leader divide the hall?', DIRECTIONS, 'vertical', read, say)
    watch = one('Open Gazebo and RViz? (y/n)', 'y', yes, read, say)
    return task, RunConfig(robots=n, distance=d, formation=f, world=world, direction=way, watch=watch)
