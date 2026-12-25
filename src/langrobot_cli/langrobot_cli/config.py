"""What the user chooses, checked before anything starts (pure, no ROS).

Limits of robots, distance and formations are not repeated here: they come from langrobot_formation.assembly_params, the one place
for them. A wrong value raises ConfigError with a sentence the user can act on."""
from dataclasses import dataclass

from langrobot_formation import assembly_params as ap


class ConfigError(ValueError):
    """The user asked for something that cannot be done; the text says what to change."""


@dataclass(frozen=True)
class World:
    """One of the owner's three worlds. name: file name in langrobot_mapscale/worlds; anchor: usual place of the leader (x, y, yaw deg);
    limit_s: time limit [simulated s] for (6-7, 4-5, 2-3) robots, taken from the longest runs so far plus a reserve."""
    key: str
    name: str
    size: str
    text: str
    anchor: tuple
    limit_s: tuple
    speed_mps: float = 0.45


WORLDS = {w.key: w for w in (
    World('warehouse', 'depot', '30 x 15 m', 'the warehouse with crates, pillars and stairs; the quickest test', (0.0, 0.0, 0.0),
          (300, 700, 900)),
    World('factory', 'factory_real', '30 x 20 m', 'a factory hall with shelves, machines and long aisles', (3.0, 5.0, 0.0),
          (900, 1500, 2400)),
    World('plant', 'factory_plant', '60 x 40 m', 'a large plant with two production lines; for finished features only', (4.0, 20.0, 0.0),
          (2400, 3600, 5400)))}
DIRECTIONS = {'vertical': 'cut lines across the leader\'s way: areas one behind the other',
              'horizontal': 'cut lines along the leader\'s way: areas side by side',
              'auto': 'the leader decides after it has measured the hall'}
SENSORS = {'lidar': 'every robot has a LiDAR', 'rgbd': 'depth cameras instead of the LiDAR (slower)',
           'd455': 'the camera of the real robot, Intel RealSense D455, on its mast'}
MAX_LIMIT_S = 14400


def _choice(name, value, table):
    v = str(value).strip().lower()
    if v not in table:
        raise ConfigError(f'{name} {value!r} is not known. Choose one of: {", ".join(table)}')
    return v


@dataclass(frozen=True)
class RunConfig:
    """A checked mapping mission (./langrobot explore)."""
    robots: int = ap.DEFAULT_ROBOTS
    distance: float = 0.8
    formation: str = 'column'
    world: str = 'warehouse'
    direction: str = 'vertical'         # the only one that has run in Gazebo
    sensor: str = 'lidar'
    time_limit: int = 0                 # 0: the usual limit of the world
    watch: bool = False
    pictures: bool = False              # save colour pictures for a 2D-to-3D model (docs/features/pictures.md)
    camera_errors: bool = False         # the simulated camera measures as badly as a real one

    def __post_init__(self):
        put = lambda k, v: object.__setattr__(self, k, v)           # noqa: E731  (frozen dataclass: set once, here)
        put('world', _choice('world', self.world, WORLDS))
        put('direction', _choice('direction', self.direction, DIRECTIONS))
        put('sensor', _choice('sensor', self.sensor, SENSORS))
        put('formation', _choice('formation', self.formation, dict.fromkeys(ap.FORMATIONS)))
        try:
            put('robots', ap._number('robots', self.robots, int))
            put('distance', ap._number('distance', self.distance, float))
            if self.robots != 1:                # one robot has no formation and no distance
                self.request()
        except ap.ParameterError as ex:
            raise ConfigError(str(ex).replace('spacing', 'distance')) from None
        if self.pictures and not self.camera:
            raise ConfigError('pictures are taken by camera robots: add --sensor rgbd')
        if self.camera_errors and self.profile not in ('rgbd_mast', 'd455_mast'):
            raise ConfigError('--camera-errors is for the camera on the mast: add --sensor rgbd --pictures')
        t = self.time_limit
        if isinstance(t, bool) or not isinstance(t, int) or not (t == 0 or 60 <= t <= MAX_LIMIT_S):
            raise ConfigError(f'time limit {t!r} must be a whole number of seconds, 60 to {MAX_LIMIT_S} (0 = the usual one)')

    @property
    def camera(self) -> bool:
        return self.sensor != 'lidar'

    @property
    def profile(self) -> str:
        """The name in langrobot_mapscale/config/sensors.yaml. With pictures the camera sits on its mast; the D455 always does."""
        return 'd455_mast' if self.sensor == 'd455' else 'rgbd_mast' if self.camera and self.pictures else self.sensor

    def request(self) -> ap.AssemblyRequest:
        return ap.AssemblyRequest(self.formation, self.robots, self.distance)

    @property
    def limit_s(self) -> int:
        big, mid, small = WORLDS[self.world].limit_s
        return self.time_limit or (big if self.robots >= 6 else mid if self.robots >= 4 else small)

    @property
    def real_time_factor(self) -> float:
        """Simulated seconds per real second this computer class keeps up with (measured; eval/division_go.sh)."""
        if self.camera and self.robots > 4:
            return 0.15     # n7_rgbd_wedge_w1 (2026-12-23): at 0.2, with two recordings, the gyro data came late and every robot stopped
        return 0.6 if self.robots <= 2 else 0.35 if self.robots <= 4 else 0.2

    def size_parameter(self) -> float:
        """The number a start layout 'formation:<name>:<number>' wants: the distance, for a circle its radius."""
        return self.distance if self.robots == 1 else self.request().catalogue_params().get('radius', self.distance)

    def warnings(self) -> list:
        """True statements about what has not been shown for this choice; none of them stops the run."""
        out = []
        if self.sensor == 'd455' and not (self.world in ('warehouse', 'factory') and self.robots == 7 and self.pictures and not self.camera_errors):
            out.append('the D455 has only been run in the warehouse and the factory with seven robots, --pictures and exact depth')
        if self.sensor == 'rgbd' and self.world == 'factory' and not (self.pictures and self.robots == 7):
            out.append('camera robots have only been run in the factory with seven robots and --pictures')
        if self.world == 'plant':
            out.append('the plant has never been run in Gazebo; it is meant for the last test of a finished feature')
        if self.direction != 'vertical':
            out.append(f'direction {self.direction}: one Gazebo run so far, it did not finish in time (docs/features/direction-choice.md)')
        ran = (1, 2, 4, 7) if self.camera else (2, 4, 7)
        if self.robots not in ran:
            out.append(f'{self.robots} robot{"s" * (self.robots > 1)}: this team size has not been run in Gazebo with this sensor')
        if self.distance < 0.8:
            out.append('distances below 0.8 m have not been run in Gazebo')
        return out
