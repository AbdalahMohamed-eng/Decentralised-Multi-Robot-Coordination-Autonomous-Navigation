"""Offline tests of the software stop gate, safety authority and fleet health (no ROS)."""
import math

from langrobot_formation.fleet_logic import (COMMUNICATION_LOST, DEGRADED, EMERGENCY_STOPPED, ESTOP, F_ASSEMBLING,
                                             F_HOLDING, F_NOT_LOCALIZED, F_SAFETY_STOP, HEALTHY, HELD,
                                             LOCALISATION_INVALID, MOTOR_FAILURE, RECOVERING, RUN, SENSOR_FAILURE,
                                             DEGRADED_OP, FORMATION_HOLD, INTACT, REFORMING, WAITING,
                                             FleetHealth, FormationIntegrity, IntegrityParams, Member, SafetyAuthority,
                                             StopGate)


def run_gate():
    a, g = SafetyAuthority('a1'), StopGate(timeout=0.5)
    assert g.blocked(0.0)                                  # nothing moves before the first heartbeat
    g.on_state(a.message(), 0.0)
    assert g.blocked(0.1) is None
    return a, g


def clear(a):
    assert a.reset('op') and a.state == HELD
    assert a.resume('op', a.code) and a.state == RUN


def test_estop_needs_reset_then_resume_with_code():
    a, g = run_gate()
    a.estop()
    g.on_state(a.message(), 0.2)
    assert g.blocked(0.2)
    assert not a.resume('op', '') and a.state == ESTOP     # resume without reset is refused
    assert not a.reset('')                                  # anonymous reset refused
    assert not a.reset('op', ['f1 SENSOR_FAILURE']) and 'SENSOR_FAILURE' in a.last_refusal
    assert a.reset('op')
    g.on_state(a.message(), 0.3)
    assert g.blocked(0.3)                                  # reset alone never moves a robot
    assert not a.resume('op', 'zzzz')
    assert not a.resume('op', a.code, ['f2 still moving'])
    assert a.resume('op', a.code)
    g.on_state(a.message(), 0.4)
    assert g.blocked(0.4) is None


def test_estop_during_hold_invalidates_the_resume_code():
    a, _ = run_gate()
    a.hold('fault')
    old = a.code
    a.estop()
    assert not a.resume('op', old) and a.state == ESTOP


def test_heartbeat_loss_latches_until_operator_resume():
    a, g = run_gate()
    assert g.blocked(1.0) == 'heartbeat lost'
    for t in (1.1, 1.2, 5.0):
        g.on_state(a.message(), t)                         # network back, same counter
        assert g.blocked(t)
    a.hold('robot latched')
    a.resume('op', a.code)
    g.on_state(a.message(), 5.1)
    assert g.blocked(5.1) is None


def test_direct_estop_does_not_depend_on_the_authority():
    a, g = run_gate()
    g.estop()
    g.on_state(a.message(), 0.2)                           # authority has not noticed yet
    assert g.blocked(0.2)
    a.estop()
    g.on_state(a.message(), 0.3)
    clear(a)
    g.on_state(a.message(), 0.4)
    assert g.blocked(0.4) is None


def test_restarted_authority_never_resumes_by_itself():
    a, g = run_gate()
    b = SafetyAuthority('b2')
    b.counter = 7
    g.on_state(b.message(), 0.2)
    assert g.blocked(0.2)
    g.on_state(b.message(), 0.3)
    assert g.blocked(0.3)
    b.hold('x')
    b.resume('op', b.code)
    g.on_state(b.message(), 0.4)
    assert g.blocked(0.4) is None


def test_gate_started_during_estop_stays_stopped():
    a = SafetyAuthority('a')
    a.estop()
    g = StopGate()
    g.on_state(a.message(), 0.0)
    assert g.blocked(0.0)


def feed(now, h, silent=(), **over):
    for name, v in h.robots.items():
        if name in silent:
            continue
        v.state_rx = v.safety_rx = v.odom_rx = v.cmd_rx = v.pose_rx = now
        v.pose = (1.0, 2.0, 0.0)
        v.status, v.safety, v.speed, v.cmd, v.along_error = F_HOLDING, 0, 0.0, 0.0, 0.0
        v.front_ok = v.rear_ok = v.lidar_ok = True
        v.latched = False
        for k, val in over.get(name, {}).items():
            setattr(v, k, val)


def step(now, h, running=True, silent=(), **over):
    feed(now, h, silent, **over)
    return h.assess(now, running)


def new_fleet():
    h = FleetHealth('leader', ['f1', 'f2'])
    step(0.0, h)
    step(0.1, h)
    assert h.all_armed
    return h


def test_silent_robot_keeps_its_pose_with_growing_uncertainty():
    h = new_fleet()
    _, _, stale, u0 = h.pose_report('f1', 0.1)
    assert not stale
    a = step(3.0, h, silent=('f1',))
    assert a.states['f1'] == COMMUNICATION_LOST and 'f1' in a.faults and 'f1' in h.robots
    pose, age, stale, u = h.pose_report('f1', 3.0)
    assert pose == (1.0, 2.0, 0.0) and age > 2 and stale and u > u0 + 0.2


def test_unknown_robot_has_unbounded_uncertainty():
    h = FleetHealth('leader', ['f1'])
    assert math.isinf(h.pose_report('f1', 0.0)[3])
    assert h.blockers(0.0)


def test_returned_robot_is_recovering_before_healthy():
    h = new_fleet()
    step(3.0, h, silent=('f1',))
    assert step(4.0, h, running=False).states['f1'] == RECOVERING
    assert h.blockers(4.0)
    assert step(6.1, h, running=False).states['f1'] == EMERGENCY_STOPPED
    assert not h.blockers(6.1)


def test_fault_states():
    for over, state, fault in (({'status': F_NOT_LOCALIZED}, LOCALISATION_INVALID, True),
                               ({'front_ok': False}, SENSOR_FAILURE, True),
                               ({'rear_ok': False}, SENSOR_FAILURE, False),
                               ({'safety': 3, 'status': F_SAFETY_STOP}, DEGRADED, False)):
        h = new_fleet()
        a = step(1.0, h, f1=over)
        assert a.states['f1'] == state and ('f1' in a.faults) is fault, (over, a)
    h = new_fleet()
    assert step(1.0, h).states['f1'] == HEALTHY


def test_motor_failure_needs_persistence_and_operator_clear():
    h = new_fleet()
    assert not step(1.0, h, f2={'cmd': 0.3}).faults
    assert not step(2.5, h, f2={'cmd': 0.3, 'speed': 0.3}).faults
    step(3.0, h, f2={'cmd': 0.3})
    assert step(5.1, h, f2={'cmd': 0.3}).states['f2'] == MOTOR_FAILURE
    assert step(20.0, h).states['f2'] == MOTOR_FAILURE          # does not clear itself
    h.clear_fault('f2')
    step(21.0, h)
    assert step(23.5, h).states['f2'] == HEALTHY


def test_latched_robot_while_swarm_runs_escalates():
    h = new_fleet()
    over = {'f1': {'latched': True, 'latch_reason': 'heartbeat lost'}}
    assert not step(1.0, h, **over).faults
    assert 'heartbeat lost' in step(2.0, h, **over).faults['f1']


def test_restarted_supervisor_is_reported():
    h = new_fleet()
    h.robots['f1'].new_instance('a')
    h.robots['f1'].new_instance('b')
    assert 'restarted' in step(1.0, h).faults['f1']


def test_blocked_follower_makes_leader_wait_until_the_column_reformed():
    h = new_fleet()
    over = {'f2': {'safety': 3, 'status': F_SAFETY_STOP}}
    assert not step(1.0, h, **over).leader_wait
    assert 'f2 BLOCKED' in step(1.6, h, **over).leader_wait
    assert step(2.0, h).leader_wait                      # must stay clear first
    far = {'f2': {'along_error': 0.9}}
    assert step(3.1, h, **far).formation == REFORMING
    assert step(5.0, h, **far).leader_wait               # still catching up
    step(6.0, h)
    a = step(7.1, h)
    assert a.formation == INTACT and not a.leader_wait


def policy(**kw):
    return FormationIntegrity(IntegrityParams(**kw))


def col(**bad):
    return [Member(f'f{i}', i, **bad.get(f'f{i}', {})) for i in range(1, 4)]


def run(fi, t0, t1, members, travel=0.0, dt=0.1):
    t, out = t0, None
    while t <= t1 + 1e-9:
        out = fi.update(members, travel, t)
        t += dt
    return out


STOP = {'stop': 'supervisor stop'}


def test_persistent_blockage_holds_the_swarm():
    fi = policy(block_timeout=5.0)
    assert run(fi, 0, 1, col(f2=STOP))[0] == WAITING
    state, wait, hold = run(fi, 1, 6, col(f2=STOP))
    assert state == FORMATION_HOLD and wait and 'persistent' in hold
    assert run(fi, 6, 20, col())[0] == FORMATION_HOLD     # clearing alone does not release it
    fi.operator_resume(21.0)
    assert run(fi, 21, 25, col())[0] == INTACT


def test_maximum_separation_triggers_waiting_without_a_stop_flag():
    fi = policy()
    assert run(fi, 0, 1, col(f3={'lag': 1.5}))[0] in (WAITING, REFORMING)
    assert run(policy(), 0, 1, col(f1={'gap': 2.5}))[1]


def test_flapping_blockage_cannot_postpone_the_timeout_forever():
    fi = policy(block_timeout=8.0)
    t, state = 0.0, None
    for _ in range(10):
        run(fi, t, t + 1.0, col(f2=STOP))
        state = run(fi, t + 1.1, t + 2.4, col(f2={'lag': 0.8}))[0]
        t += 2.5
        if state == FORMATION_HOLD or fi.state == FORMATION_HOLD:
            break
    assert fi.state == FORMATION_HOLD


def test_degraded_only_when_permitted_and_only_for_the_tail():
    assert run(policy(), 0, 8, col(f3=STOP))[0] == WAITING
    p = {'allow_degraded': True, 'degraded_after': 3.0}
    assert run(policy(**p), 0, 8, col(f2=STOP, f3=STOP))[0] == WAITING   # two exceed the limit
    assert run(policy(**p), 0, 8, col(f1=STOP))[0] == WAITING            # not the tail
    fi = policy(**p)
    state, wait, _ = run(fi, 0, 5, col(f3=STOP), travel=1.0)
    assert state == DEGRADED_OP and not wait and fi.detached == ['f3']
    assert run(fi, 5, 6, col(f3=STOP), travel=4.5)[0] == FORMATION_HOLD  # travel limit
    fi = policy(**p)
    run(fi, 0, 5, col(f3=STOP))
    assert run(fi, 5, 7, col(f3={'lag': 2.0}))[0] == REFORMING           # leader waits for the rejoin
    assert run(fi, 7, 9, col())[0] == INTACT


def test_assembly_is_not_treated_as_blocked():
    h = new_fleet()
    for t in (1.0, 2.0):
        a = step(t, h, f1={'status': F_ASSEMBLING, 'safety': 3})
    assert not a.leader_wait and not a.faults
