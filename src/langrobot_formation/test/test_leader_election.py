"""Offline tests of the leader-replacement prototype (no ROS, no Gazebo)."""
from langrobot_formation.leader_election import (ACTIVE, NO_LEADER, PROPOSED, SAFE_STOP, Candidate,
                                                 ElectionPolicy, LeaderLease, LeadershipArbiter, select)


def good(i, **kw):
    d = dict(lidar_ok=True, navigation_ready=True, battery=0.8)
    d.update(kw)
    return Candidate(i, **d)


def fleet(**over):
    return [over.get(f'r{i}', good(i)) for i in range(1, 5)]


def drop(c, rid):
    return [x for x in c if x.robot_id != rid]


def test_selection_is_by_health_not_id():
    c = [good(2, battery=0.4), good(3, localization_std=0.08), good(6, battery=0.9)]
    assert select(c, ElectionPolicy()) == 6


def test_ineligible_candidates_are_never_selected():
    p = ElectionPolicy()
    bad = [good(2, healthy=False), good(3, comm_age=2.0), good(4, localization_std=0.5),
           good(5, lidar_ok=False), good(6, navigation_ready=False), good(7, battery=0.1),
           good(8, battery=None)]
    assert select(bad, p) is None


def test_leader_failure_needs_confirmation_and_verification():
    a = LeadershipArbiter(1)
    assert a.update(fleet(), 0.0) == ACTIVE
    assert a.update(drop(fleet(), 1), 1.0) == NO_LEADER and a.assignment()['leader_id'] is None
    assert a.update(drop(fleet(), 1), 1.5) == NO_LEADER
    assert a.update(drop(fleet(), 1), 2.1) == PROPOSED and a.leader_id is None
    assert not a.verify(a.proposed, all_stationary=False)
    assert not a.verify(99, all_stationary=True)
    assert a.verify(a.proposed, all_stationary=True) and a.state == ACTIVE and a.epoch == 3


def test_returning_leader_does_not_take_over():
    a = LeadershipArbiter(1)
    for t in (0.0, 2.0):
        a.update(drop(fleet(), 1), t)
    a.verify(a.proposed, True)
    new = a.leader_id
    assert a.update(fleet(), 5.0) == ACTIVE and a.leader_id == new != 1


def test_backup_failure_then_leader_and_backup_failure_safe_stop():
    p = ElectionPolicy()
    a = LeadershipArbiter(1, p)
    only_two = [good(1), good(2), Candidate(3, battery=0.9)]        # 3 has no LiDAR
    a.update(only_two, 0.0)
    a.update(drop(only_two, 1), 1.0)
    a.update(drop(only_two, 1), 2.5)
    assert a.proposed == 2
    assert a.update([Candidate(3, battery=0.9)], 3.0) == SAFE_STOP
    assert a.update(only_two, 60.0) == SAFE_STOP                    # no automatic resumption
    a.operator_reset(61.0)
    a.update(only_two, 63.0)
    assert a.state == PROPOSED


def test_unverified_proposal_expires():
    a = LeadershipArbiter(1, ElectionPolicy(verify_timeout=2.0))
    a.update(drop(fleet(), 1), 0.0)
    a.update(drop(fleet(), 1), 1.5)
    first = a.proposed
    a.update(drop(fleet(), 1), 4.0)
    assert a.state == PROPOSED and a.proposed != first


def test_current_robot_registry_has_no_replacement():
    """Today only robot 1 carries a LiDAR and Nav2: losing it must end in SAFE_STOP."""
    swarm = [good(1)] + [Candidate(i, battery=0.9) for i in range(2, 8)]
    a = LeadershipArbiter(1)
    a.update(drop(swarm, 1), 0.0)
    assert a.update(drop(swarm, 1), 2.0) == SAFE_STOP


def test_lease_rejects_split_brain_stale_epoch_and_expiry():
    lease = LeaderLease(timeout=0.5)
    assert lease.receive(1, 1, 0.0) and lease.leader(0.2) == 1
    assert lease.leader(0.8) is None
    assert lease.receive(3, 4, 1.0) and lease.leader(1.1) == 4
    assert not lease.receive(2, 1, 1.2) and lease.leader(1.2) == 4
    assert not lease.receive(3, 5, 1.3) and lease.leader(1.3) is None      # two leaders, one epoch
    assert not lease.receive(3, 4, 1.4) and lease.leader(1.4) is None
    assert lease.receive(4, 5, 1.5) and lease.leader(1.5) == 5
