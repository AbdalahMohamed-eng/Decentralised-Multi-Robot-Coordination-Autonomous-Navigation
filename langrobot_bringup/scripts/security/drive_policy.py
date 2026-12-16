#!/usr/bin/env python3
"""Writes the SROS 2 access-control policy for LangRobot drive-command ownership.

  drive_policy.py <out.xml> robot [robot ...]

Enclaves
  /langrobot/supervisor/<ns>  the ONLY identity allowed to publish /<ns>/cmd_vel_stamped
  /langrobot/drive            the drive controller (subscribes the references)
  /langrobot/general          everything else (Nav2, followers, assembly, formation, operator tools):
                              any topic EXCEPT publishing a drive reference
This protects nothing unless the keystore's private keys are readable only by their owners
(separate OS users / separate computers) and every participant runs with ROS_SECURITY_STRATEGY=Enforce.
"""
import sys

SERVICES = ('<services reply="ALLOW" request="ALLOW"><service>*</service></services>'
            '<actions call="ALLOW" execute="ALLOW"><action>*</action></actions>')


def enclave(path, publish, subscribe, deny=()):
    body = ''.join(f'<topics publish="DENY"><topic>{t}</topic></topics>' for t in deny)
    body += f'<topics publish="ALLOW">{"".join(f"<topic>{t}</topic>" for t in publish)}</topics>'
    body += f'<topics subscribe="ALLOW">{"".join(f"<topic>{t}</topic>" for t in subscribe)}</topics>'
    return (f'<enclave path="{path}"><profiles><profile ns="/" node="{path.rsplit("/", 1)[-1]}">'
            f'{body}{SERVICES}</profile></profiles></enclave>')


def main():
    out, robots = sys.argv[1], sys.argv[2:]
    refs = [f'/{r}/cmd_vel_stamped' for r in robots]
    common = ['/rosout', '/parameter_events', '/clock']
    parts = [enclave('/langrobot/general', ['*', '/*', '/*/*', '/*/*/*', '/*/*/*/*'],
                     ['*', '/*', '/*/*', '/*/*/*', '/*/*/*/*'], deny=refs),
             enclave('/langrobot/drive', common, refs + common)]
    for r in robots:
        inputs = [f'/{r}/cmd_vel_nominal', f'/{r}/odom', f'/{r}/scan', f'/{r}/ultrasonic/*', '/langrobot/estop',
                  '/langrobot/safety_state', '/langrobot/leader_wait']
        parts.append(enclave(f'/langrobot/supervisor/{r}',
                             [f'/{r}/cmd_vel_stamped', f'/{r}/safety_status'] + common, inputs + common))
    with open(out, 'w') as fh:
        fh.write('<?xml version="1.0" encoding="UTF-8"?><policy version="0.2.0"><enclaves>'
                 + ''.join(parts) + '</enclaves></policy>\n')


if __name__ == '__main__':
    main()
