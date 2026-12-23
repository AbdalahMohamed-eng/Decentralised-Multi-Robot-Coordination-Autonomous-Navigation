import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'langrobot_mapscale')]
import interrobot as ir  # noqa: E402


def other(x, y, yaw=0.0, v=(0.0, 0.0), age=0.0, name='robot2'):
    return (name, (x, y, yaw), v, age)


def test_numbers():
    assert abs(ir.D_HARD - 0.65) < 1e-9
    assert ir.D_SLOW > ir.D_HARD and ir.R_RES > ir.D_HARD


def test_free_road_unchanged():
    v, w, info = ir.guard((0, 0, 0), 0.3, 0.0, [other(5, 0)])
    assert (v, w) == (0.3, 0.0) and info['action'] == 'none'


def test_stops_before_parked_robot():
    # closing on a parked robot dead ahead from 1.0 m
    me, v = [0.0, 0.0, 0.0], 0.3
    for _ in range(100):
        v2, w2, _ = ir.guard(tuple(me), v, 0.0, [other(1.0, 0.0)])
        me[0] += v2 * 0.1
    assert 1.0 - me[0] >= ir.D_HARD - 0.02          # stopped at the hard distance, did not go through it


def test_head_on_both_stop():
    a, b = [0.0, 0.0, 0.0], [3.0, 0.0, math.pi]
    for _ in range(200):
        va, _, _ = ir.guard(tuple(a), 0.3, 0.0, [other(b[0], b[1], b[2], (-0.3 if False else 0.0, 0.0))])
        vb, _, _ = ir.guard(tuple(b), 0.3, 0.0, [other(a[0], a[1], a[2], (0.0, 0.0), name='robot1')])
        a[0] += va * 0.1
        b[0] -= vb * 0.1
    assert b[0] - a[0] >= ir.D_HARD - 0.02


def test_moving_teammate_predicted():
    # teammate crosses my path at 0.3 m/s; I must slow or stop even though it is 1.5 m away now
    v, w, info = ir.guard((0, 0, 0), 0.3, 0.0, [other(0.9, 1.0, -math.pi / 2, (0.0, -0.3))])
    assert v < 0.3


def test_inside_hard_distance_cannot_close():
    v, w, info = ir.guard((0, 0, 0), 0.3, 0.0, [other(0.5, 0.0)])
    assert v == 0.0 and info['action'] == 'stop_inside'
    v, w, info = ir.guard((0, 0, 0), -0.2, 0.0, [other(0.5, 0.0)])
    assert v == -0.2                                  # backing away is allowed


def test_yield_backs_out_when_held():
    v, w, info = ir.guard((0, 0, 0), 0.3, 0.0, [other(0.5, 0.0)], held_s=10.0, i_yield=True)
    assert v < 0 and info['action'] == 'yield_back'


def test_reservation_same_corridor_denied_then_free():
    book = ir.ReservationBook()
    a = ir.sample_path([(x * 0.1, 0.0) for x in range(0, 100)])
    b = ir.sample_path([(10.0 - x * 0.1, 0.1) for x in range(0, 100)])    # head on, same corridor
    assert book.conflict('robot1', a, 0.0, {}) is None
    book.grant('robot1', 1, a, 0.0)
    c = book.conflict('robot2', b, 0.0, {})
    assert c is not None and c['with'] == 'robot1'
    book.release('robot1')
    assert book.conflict('robot2', b, 0.0, {}) is None


def test_reservation_different_time_and_place_ok():
    book = ir.ReservationBook()
    a = ir.sample_path([(x * 0.1, 0.0) for x in range(0, 50)])
    book.grant('robot1', 1, a, 0.0)
    far = ir.sample_path([(x * 0.1, 5.0) for x in range(0, 50)])           # 5 m away
    assert book.conflict('robot2', far, 0.0, {}) is None
    book.res['robot1'].advance((4.8, 0.0, 0.0))                             # robot1 has driven to the end
    # corrected 2026-12-22: the old route ended where robot1 is parked, and that was expected to be free
    crossing = ir.sample_path([(2.0, 3.0 - x * 0.1) for x in range(0, 60)])  # crosses behind robot1, ends elsewhere
    assert book.conflict('robot2', crossing, 0.0, {}) is None
    onto = ir.sample_path([(x * 0.1, 0.0) for x in range(0, 50)])            # ends on robot1's parking place
    assert book.conflict('robot2', onto, 0.0, {})['kind'] == 'route'


def test_parked_robot_blocks_route_through_it():
    book = ir.ReservationBook()
    p = ir.sample_path([(x * 0.1, 0.0) for x in range(0, 50)])
    c = book.conflict('robot1', p, 0.0, {'robot1': (0, 0, 0), 'robot2': (2.5, 0.2, 0)})
    assert c is not None and c['kind'] == 'parked'


def test_progressive_release():
    book = ir.ReservationBook()
    a = ir.sample_path([(x * 0.1, 0.0) for x in range(0, 100)])
    book.grant('robot1', 1, a, 0.0)
    r = book.res['robot1']
    n0 = len(r.remaining())
    r.advance((6.0, 0.0, 0.0))
    assert len(r.remaining()) < n0 - 15


def test_expiry():
    book = ir.ReservationBook()
    book.grant('robot1', 1, ir.sample_path([(x * 0.1, 0.0) for x in range(0, 50)]), 0.0)
    assert book.expired(1000.0) == ['robot1']
