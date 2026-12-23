#!/usr/bin/env python3
"""Drive-command ownership under SROS 2, on the REAL safety supervisor and the real final topic
name (/follower_6/cmd_vel_stamped). A subscriber stands in for the drive controller. No Gazebo.

    unshare -Urn sh -c 'ip link set lo up multicast on; ip route add 224.0.0.0/4 dev lo; \
        python3 test_drive_ownership.py <out.json>'
"""
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROBOT = 'follower_6'
DOMAIN = '42'
HERE = os.path.dirname(os.path.abspath(__file__))


def env_for(keystore, enclave=None, secure=True):
    e = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for k in ('ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENCLAVE_OVERRIDE'):
        e.pop(k, None)
    if secure:
        e.update(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_KEYSTORE=keystore)
        if enclave:
            e['ROS_SECURITY_ENCLAVE_OVERRIDE'] = enclave
    return e


# ------------------------------------------------------------ roles (child processes)
def role_sink(path):
    """Stands in for the drive controller: logs (wall time, v) of every received reference."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    rclpy.init()
    n = rclpy.create_node('drive')
    fh = open(path, 'a', buffering=1)
    n.create_subscription(TwistStamped, f'/{ROBOT}/cmd_vel_stamped',
                          lambda m: fh.write(f'{time.time():.3f} {m.twist.linear.x:.3f}\n'), 50)
    rclpy.spin(n)


def role_feeder(ctrl):
    """Sensors, odometry, a nominal command, the E-stop and the safety-authority heartbeat."""
    import rclpy
    import yaml
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Range
    from std_msgs.msg import Bool, String
    rclpy.init()
    n = rclpy.create_node('general')
    from ament_index_python.packages import get_package_share_directory
    cfg = yaml.safe_load(open(os.path.join(get_package_share_directory('langrobot_bringup'), 'config',
                                           'ultrasonic.yaml')))
    ranges = [(s['name'], n.create_publisher(Range, f'/{ROBOT}/ultrasonic/{s["name"]}', 10)) for s in cfg['sensors']]
    odom = n.create_publisher(Odometry, f'/{ROBOT}/odom', 10)
    nom = n.create_publisher(TwistStamped, f'/{ROBOT}/cmd_vel_nominal', 10)
    state = n.create_publisher(String, '/langrobot/safety_state', 10)
    estop = n.create_publisher(Bool, '/langrobot/estop', 10)

    def tick():
        c = json.load(open(ctrl))
        for _, pub in ranges:
            m = Range(min_range=0.03, max_range=2.5, range=math.inf)
            m.header.stamp = n.get_clock().now().to_msg()
            pub.publish(m)
        odom.publish(Odometry())
        t = TwistStamped()
        t.header.stamp = n.get_clock().now().to_msg()
        t.twist.linear.x = 0.3
        nom.publish(t)
        if c['state']:
            state.publish(String(data=f"{c['state']}|{c.get('instance', 'A')}|{c['counter']}|test"))
        if c['estop']:
            estop.publish(Bool(data=True))
    n.create_timer(0.05, tick)
    rclpy.spin(n)


def role_rogue(value, log):
    """Publishes directly on the final drive topic; records whether the middleware let it."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    fh = open(log, 'a', buffering=1)
    try:
        rclpy.init()
        n = rclpy.create_node('rogue')
        pub = n.create_publisher(TwistStamped, f'/{ROBOT}/cmd_vel_stamped', 10)
    except Exception as ex:      # noqa: BLE001
        fh.write(f'REFUSED {type(ex).__name__}: {str(ex)[:300]}\n')
        return
    fh.write('publisher created\n')

    def tick():
        m = TwistStamped()
        m.twist.linear.x = float(value)
        pub.publish(m)
    n.create_timer(0.03, tick)
    rclpy.spin(n)


# ------------------------------------------------------------ test sequence
def main(out):
    tmp = tempfile.mkdtemp(prefix='langrobot_sros_')
    ks, foreign = os.path.join(tmp, 'ks'), os.path.join(tmp, 'foreign')
    for d in (ks, foreign):
        subprocess.run([os.path.join(HERE, 'make_keystore.sh'), d, ROBOT], check=True, stdout=subprocess.DEVNULL)
    ctrl, sinklog = os.path.join(tmp, 'ctrl.json'), os.path.join(tmp, 'sink.txt')
    state = {'state': 'RUN', 'counter': 0, 'estop': False}

    def put(**kw):
        state.update(kw)
        with open(ctrl + '.new', 'w') as fh:
            json.dump(state, fh)
        os.replace(ctrl + '.new', ctrl)
    put()
    open(sinklog, 'w').close()
    procs = []

    def start(cmd, env, log):
        p = subprocess.Popen(cmd, env=env, stdout=open(os.path.join(tmp, log), 'a'), stderr=subprocess.STDOUT,
                             start_new_session=True)
        procs.append(p)
        return p

    def me(*a):
        return [sys.executable, os.path.abspath(__file__), *a]

    def supervisor(secure=True, keystore=ks):
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        exe = os.path.join(get_package_prefix('langrobot_formation'), 'lib', 'langrobot_formation', 'ultrasonic_safety')
        cfg = os.path.join(get_package_share_directory('langrobot_bringup'), 'config', 'ultrasonic.yaml')
        args = [exe, '--ros-args', '-r', f'__ns:=/{ROBOT}', '-r', '__node:=ultrasonic_safety', '-p', 'robot_id:=7',
                '-p', f'robot_name:={ROBOT}', '-p', f'config_file:={cfg}', '-p', 'require_safety_authority:=true']
        return start(args, env_for(keystore, f'/langrobot/supervisor/{ROBOT}', secure), 'supervisor.log')

    def stop(p):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()

    def window(dur=3.0, settle=1.0):
        time.sleep(settle)
        t0 = time.time()
        time.sleep(dur)
        vals = [float(v) for t, v in (line.split() for line in open(sinklog)) if t0 <= float(t) <= t0 + dur]
        kinds = {'supervisor_moving': sum(abs(v - 0.3) < 1e-3 for v in vals), 'zero': sum(abs(v) < 1e-3 for v in vals),
                 'rogue_unsecured': sum(abs(v + 0.5) < 1e-3 for v in vals),
                 'rogue_general_enclave': sum(abs(v + 0.6) < 1e-3 for v in vals),
                 'rogue_stolen_key': sum(abs(v + 0.7) < 1e-3 for v in vals),
                 'rogue_foreign_ca': sum(abs(v + 0.9) < 1e-3 for v in vals)}
        return {'messages': len(vals), **kinds}

    res, cases = {}, {}

    def case(name, expect, got, ok):
        cases[name] = {'expected': expect, 'actual': got, 'pass': bool(ok)}
        print(name, 'PASS' if ok else 'FAIL', got, flush=True)

    # ---- control experiment: no security
    start(me('sink', sinklog), env_for(ks, secure=False), 'sink0.log')
    start(me('feeder', ctrl), env_for(ks, secure=False), 'feeder0.log')
    supervisor(secure=False)
    start(me('rogue', '-0.5', os.path.join(tmp, 'rogue0.log')), env_for(ks, secure=False), 'r0.log')
    w = window(3.0, 6.0)
    case('S0_control_without_security', 'rogue reaches the drive (the known gap)', w, w['rogue_unsecured'] > 10)
    for p in procs:
        stop(p)
    # ---- security enforced
    open(sinklog, 'w').close()
    start(me('sink', sinklog), env_for(ks, '/langrobot/drive'), 'sink.log')
    start(me('feeder', ctrl), env_for(ks, '/langrobot/general'), 'feeder.log')
    sup = supervisor()
    w = window(3.0, 8.0)
    case('S1_authorised_commands', 'supervisor commands arrive', w, w['supervisor_moving'] > 30)
    r1 = start(me('rogue', '-0.5', os.path.join(tmp, 'rogue1.log')), env_for(ks, secure=False), 'r1.log')
    r2 = start(me('rogue', '-0.6', os.path.join(tmp, 'rogue2.log')), env_for(ks, '/langrobot/general'), 'r2.log')
    r3 = start(me('rogue', '-0.9', os.path.join(tmp, 'rogue3.log')),
               env_for(foreign, f'/langrobot/supervisor/{ROBOT}'), 'r3.log')
    w = window(4.0, 6.0)
    w['general_enclave_rogue_log'] = open(os.path.join(tmp, 'rogue2.log')).read()[:300]
    case('S2_unsecured_direct_publisher', 'nothing delivered', w, w['rogue_unsecured'] == 0 and w['supervisor_moving'] > 30)
    case('S3_authenticated_but_unauthorised_publisher', 'refused by access control', w,
         w['rogue_general_enclave'] == 0)
    case('S4_other_certificate_authority', 'rejected', w, w['rogue_foreign_ca'] == 0)
    put(estop=True, state='ESTOP')
    w = window(4.0, 1.0)
    case('S5_estop_with_rogues_active', 'only zero commands', w,
         w['messages'] > 10 and w['zero'] == w['messages'])
    stop(sup)
    w = window(3.0, 1.0)
    case('S6_supervisor_crash', 'no commands at all: the controller reference timeout stops the drive', w,
         w['messages'] == 0)
    sup = supervisor()
    w = window(4.0, 6.0)
    case('S7_supervisor_restart_during_estop', 'stays zero', w, w['supervisor_moving'] == 0 and w['zero'] == w['messages'])
    put(estop=False, state='HELD')
    w = window()
    case('S8_reset_without_resume', 'stays zero', w, w['supervisor_moving'] == 0 and w['messages'] == w['zero'])
    put(state='RUN', counter=1)
    w = window()
    case('S9_explicit_resume', 'authorised commands again', w, w['supervisor_moving'] > 30)
    put(state=None)
    w = window(3.0, 1.5)
    case('S10_network_partition', 'heartbeat lost: zero', w, w['supervisor_moving'] == 0 and w['messages'] == w['zero'])
    put(state='RUN', counter=1)
    w = window()
    case('S11_reconnection_without_operator', 'stays zero', w, w['supervisor_moving'] == 0 and w['messages'] == w['zero'])
    put(state='RUN', counter=2)
    w = window()
    case('S12_reconnection_after_resume', 'authorised commands again', w, w['supervisor_moving'] > 30)
    dup = supervisor()
    w = window(3.0, 6.0)
    case('S13_duplicate_supervisor_with_valid_identity', 'DDS cannot tell them apart (LIMITATION)', w,
         w['supervisor_moving'] > 80)
    stop(dup)
    put(estop=True, state='ESTOP')
    r4 = start(me('rogue', '-0.7', os.path.join(tmp, 'rogue4.log')), env_for(ks, f'/langrobot/supervisor/{ROBOT}'), 'r4.log')
    w = window(4.0, 6.0)
    case('S14_stolen_supervisor_key', 'ACCEPTED: key files must be protected by the OS (LIMITATION)', w,
         w['rogue_stolen_key'] > 10)
    for p in procs:
        stop(p)
    del r1, r2, r3, r4
    res['cases'] = cases
    res['enforced_ok'] = all(c['pass'] for k, c in cases.items())
    res['logs'] = tmp
    for f in os.listdir(tmp):
        if f.endswith('.log'):
            shutil.copy(os.path.join(tmp, f), os.path.join(os.path.dirname(out), f'sros_{f}'))
    with open(out, 'w') as fh:
        json.dump(res, fh, indent=1)
    print('all expectations met:', res['enforced_ok'])


if __name__ == '__main__':
    if sys.argv[1] in ('sink', 'feeder'):
        {'sink': role_sink, 'feeder': role_feeder}[sys.argv[1]](sys.argv[2])
    elif sys.argv[1] == 'rogue':
        role_rogue(sys.argv[2], sys.argv[3])
    else:
        main(os.path.abspath(sys.argv[1]))
