#!/usr/bin/env python3
"""Offline dry-run of the Tier 2 session control logic (no ROS graph, no Gazebo): every step outcome is drawn at
random; every one of the 91 trial IDs must be recorded exactly once (PASS / FAIL / BLOCKED), whatever fails."""
import collections
import contextlib
import io
import json
import random
import sys

import probe_universal as pu
import tier2_matrix as tm


def fake(sid, rng, fail_p):
    s = object.__new__(pu.Session)
    s.n = None
    spec = tm.SESSIONS.get(sid) or tm.LEAN_SESSIONS[sid]
    s.sid, s.env = sid, spec['env']
    s.spec, s.expected, s.trials, s.blocked = json.loads(json.dumps(spec)), tm.EXPECTED, [], ''
    s.phase = lambda: 'READY'

    def generic(step, *a):
        ok = rng.random() > fail_p
        if 'id' in step:
            s.record(step, 'PASS' if ok else 'FAIL', {}, {})
        return ok
    for name in ('op_init', 'op_init_wait', 'op_execute', 'op_hold', 'op_nav', 'op_estop_exec', 'op_estop_nav',
                 'op_fault_exec', 'op_fault_nav'):
        setattr(s, name, generic)
    s.back_to_column = lambda: rng.random() > 0.3
    return s


def main():
    for label, sessions, ids in (('full plan', list(tm.SESSIONS), {t['id'] for t in tm.trials()}),
                                 ('lean plan', list(tm.LEAN_ORDER), {t['id'] for t in tm.lean_trials()})):
        check(label, sessions, ids)
    return 0


def check(label, sessions, ids):
    for fail_p in (0.0, 0.3, 0.7, 1.0):
        for rep in range(50):
            rng, seen = random.Random(rep), collections.Counter()
            with contextlib.redirect_stdout(io.StringIO()):
                for sid in sessions:
                    for t in fake(sid, rng, fail_p).run():
                        seen[t['id']] += 1
            assert set(seen) == ids and all(v == 1 for v in seen.values()), (fail_p, rep)
        print(f'{label}, fail probability {fail_p}: {len(ids)}/{len(ids)} trial IDs recorded exactly once in 50 random runs')


if __name__ == '__main__':
    sys.exit(main())
