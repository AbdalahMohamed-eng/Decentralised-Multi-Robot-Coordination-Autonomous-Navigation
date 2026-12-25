"""A message box of its own for every program that a launch file starts (ROS-free).

Fast DDS (2.6, ROS 2 Humble) keeps the incoming messages of a program in shared memory, /dev/shm/fastrtps_port<n>. A starting program takes the
first free number. When a program ended without a good-bye, its box is replaced by a new one of the same name, but programs that already sent to
the old box go on sending into it. The program that inherited the number never hears them, and nothing reports an error; when the last of them lets
go of the old box, the library deletes the new one by its name. In a run the controller spawner of the last robot ends just before 50 programs start:
the allocator (n7_fact_dc2 2026-12-25) or the SLAM of a robot (n7_ware_v2) became deaf. docs/TEST_RESULTS.md 5cj; eval/message_start_test.py shows it
in seconds. With numbers given beforehand, and none given twice, nobody inherits a box.
Several launch files on one computer (eval/launch_split.sh) give the same numbers: where one is taken, the library searches as before."""
import os
import re

FIRST = 8                      # below: programs without a number of their own (Gazebo, recorder, ros2 commands); they search from 0 upward
LAST = 119                     # the ports of a ROS domain end here (7400 + 250 x domain + 10 + 2 x number); above begins the next domain
ENV = 'FASTRTPS_DEFAULT_PROFILES_FILE'
# what Fast DDS does without a profile, plus a place for the number (robots with a computer of their own)
PLAIN = ('<?xml version="1.0" encoding="UTF-8"?>\n<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><profiles>\n'
         '  <participant profile_name="langrobot" is_default_profile="true"><rtps></rtps></participant>\n</profiles></dds>\n')


def with_number(xml: str, number: int) -> str:
    """The profile with this participant number. One default participant profile without a number is expected."""
    if '<participantID>' in xml:
        raise ValueError('the message profile has a participantID already')
    out, n = re.subn(r'(<participant\b[^>]*is_default_profile="true"[^>]*>\s*<rtps>)', rf'\g<1><participantID>{number}</participantID>', xml)
    if n != 1:
        raise ValueError(f'the message profile has {n} default participants with <rtps>, 1 expected')
    return out


class Numbers:
    """Hands out numbers; writes one profile file per program to out_dir. profile: the file to start from, None: the library's own settings."""

    def __init__(self, profile, out_dir):
        self.xml = PLAIN
        if profile:
            with open(profile, encoding='utf-8') as fh:
                self.xml = fh.read()
        self.out_dir, self.next = out_dir, FIRST
        os.makedirs(out_dir, exist_ok=True)

    def env(self) -> dict:
        """Environment of the next program."""
        if self.next > LAST:
            raise ValueError(f'more than {LAST - FIRST + 1} programs: no message box left on this computer')
        path = os.path.join(self.out_dir, f'dds_{self.next}.xml')
        self._write(path)
        return {ENV: path}

    def renew(self, path) -> bool:
        """A program that is started again reads the same file: another number goes in, else it inherits its own dead box. False: none left."""
        if self.next > LAST:
            return False
        self._write(path)
        return True

    def _write(self, path):
        with open(path + '.new', 'w', encoding='utf-8') as fh:
            fh.write(with_number(self.xml, self.next))
        os.replace(path + '.new', path)
        self.next += 1
