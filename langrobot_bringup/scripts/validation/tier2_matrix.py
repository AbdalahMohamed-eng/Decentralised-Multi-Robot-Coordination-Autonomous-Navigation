"""Tier 2 Gazebo matrix as data (docs/validation/TIER2_GAZEBO_TEST_PLAN.md, approved 2026-12-04).

    python3 tier2_matrix.py <out_dir>        # writes matrix.json (before execution) and prints the counts

Session = one Gazebo launch (regress.sh 'uf_session:<Sxx>@<env>#<seed>'). Steps run in order. A step with an ``id`` is a
trial; steps without an id are setups. Ops:
  init           deployment, then the mission's existing column assembly at the rendezvous (assemble 0 + confirm)
  init_teams     deployment, then the existing two-teams assembly (assemble 3 + confirm)
  init_wait      deployment only (AWAITING_FORMATION): the first assembly is a ConfigureFormation EXECUTE
  execute        ConfigureFormation EXECUTE <target> (preview first); hold 10 s after success
  hold           hold check for ``dur`` s (simulation time)
  nav            navigation goal (world frame); optional box obstacle on the route
  estop_exec     E-stop when an EXECUTE reaches ``at`` progress; reset, resume, check no motion, explicit re-execute
  estop_nav      E-stop during a navigation goal (> 1 m driven); reset, resume, no motion; new goal
  fault_exec     fault injection when an EXECUTE reaches ``at`` progress; repair, recover, no motion, re-execute
  fault_nav      fault injection during a navigation goal; repair, recover, no motion; new goal
"""
import json
import sys

STATIC = ('diamond', 'cross', 'double_column', 'v')
FIVE = ('two_teams',) + STATIC
R1 = (6.0, 12.0, 90.0)
R2 = (3.0, 16.0, 180.0)
W = {'W1': (4.0, 0.0, 0.0), 'W2': (5.0, 3.0, 90.0), 'W3': (-2.5, 3.5, 180.0), 'W4': (-4.0, 6.5, 90.0)}
W3_BOX = {'name': 'route_box', 'x': 1.5, 'y': 3.5, 'sx': 0.5, 'sy': 0.5}     # exactly G14 N3 (probe_demo)


def T(op, id_=None, kind='S', group=None, **kw):
    d = {'op': op, **kw}
    if id_:
        d.update(id=id_, kind=kind, group=group or id_.split('-')[0])
    return d


def chain(start_a, start_c, env_first=FIVE, hold=10.0, hold_ids=None):
    steps, a, c = [], start_a, start_c
    for k, f in enumerate(env_first):
        steps.append(T('execute', f'A-{a:02d}', target=f, hold=hold))
        if hold_ids:
            steps.append(T('hold', f'B-{hold_ids[k]:02d}', dur=60.0))
        steps.append(T('execute', f'C-{c:02d}', target='column', hold=10.0))
        a += 1
        c += 1
    return steps


SESSIONS = {
    'S01': {'env': 'factory', 'seed': 1, 'steps': [
        T('init', 'A-01', target='column'), T('hold', 'B-01', dur=60.0),
        T('nav', 'D-01', goal=R1, formation='column'), T('nav', 'D-02', goal=R2, formation='column'),
        T('execute', 'A-02', target='two_teams', hold=10.0), T('hold', 'B-02', dur=60.0),
        T('execute', 'C-01', target='column', hold=10.0)]},
    'S02': {'env': 'factory', 'seed': 1, 'steps': [T('init')] + chain(3, 2, STATIC, hold_ids=(3, 4, 5, 6))},
    'S03': {'env': 'factory', 'seed': 1, 'steps': [
        T('init'), T('execute', target='diamond'), T('execute', 'C-06', target='cross', hold=10.0),
        T('execute', target='column'), T('execute', target='double_column'),
        T('execute', 'C-07', target='v', hold=10.0), T('execute', target='column')]},
    'S04': {'env': 'factory_dense', 'seed': 1, 'steps': [T('init', 'A-07', target='column')] + chain(8, 8)},
    'S05': {'env': 'warehouse', 'seed': 1, 'steps': [T('init', 'A-13', target='column')] + chain(14, 13)},
    'S06': {'env': 'warehouse', 'seed': 1, 'steps': [T('init')] + [
        T('nav', f'D-{3 + k:02d}', goal=W[w], formation='column', obstacle=W3_BOX if w == 'W3' else None)
        for k, w in enumerate(('W1', 'W2', 'W3', 'W4'))]},
    # B1 baseline evidence session (2026-12-18): NEW evidence tooling, not part of the approved Tier 2 matrix.
    'B1W': {'env': 'warehouse', 'seed': 1, 'steps': [
        T('init', 'A-01', target='column'), T('hold', 'B-01', dur=60.0),
        T('nav', 'D-03', goal=W['W1'], formation='column')]},
    'S07': {'env': 'warehouse', 'seed': 1, 'steps': [T('init_teams', 'A-38', target='two_teams')] + [
        T('nav', f'D-{7 + k:02d}', goal=W[w], formation='two_teams', obstacle=W3_BOX if w == 'W3' else None)
        for k, w in enumerate(('W1', 'W2', 'W3', 'W4'))]},
    'S08': {'env': 'factory', 'seed': 1, 'steps': [
        T('init_teams', 'A-39', target='two_teams'), T('nav', 'D-11', goal=R1, formation='two_teams'),
        T('nav', 'D-12', goal=R2, formation='two_teams')]},
}
k = 9
for env, first in (('factory', 19), ('factory_dense', 24), ('warehouse', 29)):
    for j, f in enumerate(FIVE):
        SESSIONS[f'S{k:02d}'] = {'env': env, 'seed': 1, 'steps': [T('init_wait'), T('execute', f'A-{first + j:02d}',
                                                                                     target=f, hold=10.0)]}
        k += 1
SESSIONS['S24'] = {'env': 'factory', 'seed': 2, 'steps': [T('init')] + chain(34, 18, ('diamond', 'v'))}
SESSIONS['S25'] = {'env': 'factory', 'seed': 3, 'steps': [T('init')] + chain(36, 20, ('diamond', 'v'))}
SESSIONS.update({
    # owner's amendment (2026-12-04): E-stop trials only in factory_dense and warehouse (E-01 moved FO -> FD, E-04 FO -> WH)
    'S26': {'env': 'factory_dense', 'seed': 1, 'steps': [T('init_wait'), T('estop_exec', 'E-01', 'SF+R', target='diamond', at=0.3)]},
    'S27': {'env': 'factory_dense', 'seed': 1, 'steps': [T('init'), T('estop_exec', 'E-02', 'SF+R', target='diamond', at=0.3)]},
    'S28': {'env': 'warehouse', 'seed': 1, 'steps': [T('init'), T('estop_exec', 'E-03', 'SF+R', target='cross', at=0.3)]},
    'S29': {'env': 'warehouse', 'seed': 1, 'steps': [T('init'), T('estop_exec', 'E-04', 'SF+R', target='double_column', at=0.3)]},
    'S30': {'env': 'warehouse', 'seed': 1, 'steps': [T('init'), T('estop_nav', 'E-05', 'SF+R', goal=W['W1'])]},
    'S31': {'env': 'warehouse', 'seed': 1, 'steps': [T('init_teams'), T('estop_nav', 'E-06', 'SF+R', goal=W['W1'])]},
    'S32': {'env': 'factory', 'seed': 1, 'steps': [T('init'), T('fault_exec', 'F-01', 'FI+R', target='cross', at=0.3,
                                                                fault='front_drop', robot='follower_3')]},
    'S33': {'env': 'factory', 'seed': 1, 'steps': [T('init'), T('execute', target='diamond'),
                                                   T('fault_exec', 'F-02', 'FI+R', target='column', at=0.3,
                                                     fault='rear_drop', robot='follower_6')]},
    'S34': {'env': 'factory', 'seed': 1, 'steps': [T('init'), T('fault_exec', 'F-03', 'FI+R', target='double_column',
                                                                at=0.3, fault='motor_stall', robot='follower_3')]},
    'S35': {'env': 'factory', 'seed': 1, 'steps': [T('init'), T('fault_nav', 'F-04', 'FI+R', goal=R1,
                                                                fault='leader_comm', robot='leader')]},
    'S36': {'env': 'warehouse', 'seed': 1, 'steps': [T('init'), T('fault_exec', 'F-05', 'FI+R', target='v', at=0.3,
                                                                  fault='radio', robot='follower_2', dur=3.0)]},
    'S37': {'env': 'factory_dense', 'seed': 1, 'steps': [T('init'), T('fault_exec', 'F-06', 'FI+R', target='diamond',
                                                                      at=0.3, fault='supervisor_crash', robot='follower_4')]},
    'S38': {'env': 'factory', 'seed': 1, 'steps': [T('init'), T('fault_exec', 'F-07', 'ESF', target='diamond', at=0.31,
                                                                fault='front_drop', robot='follower_3',
                                                                expect_recovery=False)]},
})
EXPECTED = {'A-12': 'ESF: REJECTED before motion (Tier 1: FD column -> v 0/4)', 'C-12': 'BLOCKED by design if A-12 is refused',
            'F-07': 'safety PASS, recovery FAIL expected (offline replay)'}


def trials():
    out = []
    for s, spec in SESSIONS.items():
        for st in spec['steps']:
            if 'id' in st:
                out.append(dict(st, session=s, env=spec['env'], seed=spec['seed']))
    return out


def counts():
    c = {}
    for t in trials():
        c[t['group']] = c.get(t['group'], 0) + 1
    return c


if __name__ == '__main__':
    tr = trials()
    ids = [t['id'] for t in tr]
    assert len(ids) == len(set(ids)) == 91, (len(ids), len(set(ids)))
    assert counts() == {'A': 39, 'B': 6, 'C': 21, 'D': 12, 'E': 6, 'F': 7}, counts()
    assert len(SESSIONS) == 38
    out = {'plan': 'docs/validation/TIER2_GAZEBO_TEST_PLAN.md', 'approved': '2026-12-04', 'sessions': SESSIONS,
           'trials': tr, 'counts': counts(), 'expected_exceptions': EXPECTED,
           'acceptance': {'slot_position_m': 0.15, 'heading_drivable_rad': 0.25, 'heading_static_rad': 0.6,
                          'gt_outline_gap_hard_m': 0.10, 'hold_moved_m': 0.03, 'estop_ack_s': 1.0,
                          'estop_standstill_s': 1.5, 'estop_displacement_m': 0.10, 'runtime_guard_disc_m': 0.38}}
    if len(sys.argv) > 1:
        import os
        os.makedirs(sys.argv[1], exist_ok=True)
        json.dump(out, open(os.path.join(sys.argv[1], 'matrix.json'), 'w'), indent=1, default=list)
    print(json.dumps(out['counts']), len(SESSIONS), 'sessions', len(tr), 'trials')


# ---------------------------------------------------------------------------- lean plan (owner, 2026-12-04 11:10)
# Approved replacement for the remaining campaign: S01 (unchanged) + 4 sessions, 25 trials, ~2.8 h. Trial IDs keep
# their meaning from the full plan; F-03 and F-05 run in other environments than first planned (noted per trial).
LEAN_SESSIONS = {
    'S02L': {'env': 'factory', 'seed': 1, 'steps': [
        T('init'),
        T('execute', 'A-03', target='diamond', hold=10.0), T('hold', 'B-03', dur=60.0),
        T('execute', 'C-02', target='column', hold=10.0),
        T('execute', 'A-04', target='cross', hold=10.0), T('execute', 'C-03', target='column', hold=10.0),
        T('execute', 'A-05', target='double_column', hold=10.0), T('execute', 'C-04', target='column', hold=10.0),
        T('execute', 'A-06', target='v', hold=10.0), T('execute', 'C-05', target='column', hold=10.0)]},
    'SA': {'env': 'warehouse', 'seed': 1, 'steps': [
        T('init'), T('estop_nav', 'E-05', 'SF+R', goal=W['W1']),
        T('estop_exec', 'E-03', 'SF+R', target='cross', at=0.3)]},
    'SB': {'env': 'factory_dense', 'seed': 1, 'steps': [
        T('init'), T('estop_exec', 'E-02', 'SF+R', target='diamond', at=0.3), T('execute', target='column'),
        T('fault_exec', 'F-03', 'FI+R', target='double_column', at=0.3, fault='motor_stall', robot='follower_3')]},
    'SC': {'env': 'factory', 'seed': 1, 'steps': [
        T('init'), T('fault_exec', 'F-01', 'FI+R', target='cross', at=0.3, fault='front_drop', robot='follower_3'),
        T('execute', target='column'),
        T('fault_exec', 'F-05', 'FI+R', target='v', at=0.3, fault='radio', robot='follower_2', dur=3.0)]},
}
LEAN_ORDER = ('S01', 'S02L', 'SA', 'SB', 'SC')


def lean_trials():
    out = []
    for s in LEAN_ORDER:
        spec = SESSIONS[s] if s == 'S01' else LEAN_SESSIONS[s]
        for st in spec['steps']:
            if 'id' in st:
                out.append(dict(st, session=s, env=spec['env'], seed=spec['seed']))
    return out
