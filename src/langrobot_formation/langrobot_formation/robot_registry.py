"""Permanent robot identity: loads and validates the robot registry (config/robots.yaml).

Pure Python (no ROS). Every node that needs identity gets it from here (directly or through
launch parameters), so a robot's ID never depends on colour, namespace order or array index.
"""
from dataclasses import dataclass

import yaml

ROLES = ('leader', 'follower')


@dataclass(frozen=True)
class RobotInfo:
    id: int
    namespace: str
    role: str
    color: tuple = (0.8, 0.8, 0.8)

    @property
    def is_leader(self):
        return self.role == 'leader'

    @property
    def label(self):
        return f'ID {self.id} {self.namespace}'


class RegistryError(ValueError):
    pass


class RobotRegistry:

    def __init__(self, robots):
        self._by_id, self._by_ns = {}, {}
        for r in robots:
            self.register(r)
        self.validate()

    def register(self, r):
        if not isinstance(r.id, int) or isinstance(r.id, bool) or not 1 <= r.id <= 255:
            raise RegistryError(f'robot id must be an integer 1..255, got {r.id!r}')
        if r.id in self._by_id:
            raise RegistryError(f'duplicate robot id {r.id} ({self._by_id[r.id].namespace} and {r.namespace})')
        if not r.namespace or not r.namespace.replace('_', '').isalnum() or r.namespace[0].isdigit():
            raise RegistryError(f'invalid namespace {r.namespace!r}')
        if r.namespace in self._by_ns:
            raise RegistryError(f'duplicate namespace {r.namespace!r}')
        if r.role not in ROLES:
            raise RegistryError(f'role must be one of {ROLES}, got {r.role!r}')
        self._by_id[r.id] = r
        self._by_ns[r.namespace] = r

    def validate(self):
        leaders = [r for r in self._by_id.values() if r.is_leader]
        if len(leaders) != 1:
            raise RegistryError(f'exactly one leader required, found {len(leaders)}')

    # ------------------------------------------------------------ queries
    @property
    def leader(self):
        return next(r for r in self._by_id.values() if r.is_leader)

    @property
    def followers(self):
        """Followers ordered by permanent id."""
        return sorted((r for r in self._by_id.values() if not r.is_leader), key=lambda r: r.id)

    @property
    def robots(self):
        """Leader first, then followers by id."""
        return [self.leader] + self.followers

    def by_id(self, rid):
        return self._by_id[rid]

    def by_namespace(self, ns):
        return self._by_ns[ns]

    def id_of(self, ns):
        return self._by_ns[ns].id

    def __len__(self):
        return len(self._by_id)


def load_registry(path):
    with open(path) as fh:
        data = yaml.safe_load(fh)
    robots = []
    for e in data.get('robots', []):
        robots.append(RobotInfo(id=e['id'], namespace=str(e['namespace']), role=str(e['role']),
                                color=tuple(float(c) for c in e.get('color', (0.8, 0.8, 0.8)))))
    return RobotRegistry(robots)
