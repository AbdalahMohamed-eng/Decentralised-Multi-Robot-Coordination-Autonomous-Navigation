"""eval/preflight.sh removes shared memory that nobody uses any more, and nothing that is in use (n7_pictures_front2 2026-12-23)."""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
DEAD, USED, OTHER = '/dev/shm/fastrtps_test_dead_7f3a', '/dev/shm/fastrtps_test_used_7f3a', '/dev/shm/other_test_7f3a'


@pytest.mark.skipif(not shutil.which('fuser'), reason='fuser is not installed')
def test_only_files_without_an_owner_are_removed():
    text = open(os.path.join(HERE, '..', 'eval', 'preflight.sh')).read()
    block = text[text.index('gone=0'):text.index('t0=$(date')]
    block = block.replace('/dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*', '/dev/shm/fastrtps_test_*')       # only the files of this test
    try:
        for f in (DEAD, USED, OTHER):
            open(f, 'w').close()
        with open(USED):
            out = subprocess.run(['bash', '-uc', block + '\ntrue'], capture_output=True, text=True, timeout=20)
        assert not os.path.exists(DEAD) and os.path.exists(USED) and os.path.exists(OTHER)
        assert 'removed 1 shared-memory files' in out.stdout and out.returncode == 0
    finally:
        for f in (DEAD, USED, OTHER):
            if os.path.exists(f):
                os.remove(f)
