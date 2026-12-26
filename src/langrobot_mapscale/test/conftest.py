"""The tests have a ROS network of their own: they must never meet a simulation or a robot that is running (see langrobot_formation/test/conftest.py)."""
import os

os.environ['ROS_DOMAIN_ID'] = str(20 + os.getpid() % 30)         # runs: 0, replay: 78; another one for tests that run at the same time
os.environ['ROS_LOCALHOST_ONLY'] = '1'
