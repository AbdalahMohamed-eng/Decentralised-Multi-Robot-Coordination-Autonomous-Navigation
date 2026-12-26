"""The tests take the package of this folder, not an installed one, and have a ROS network of their own.
2026-12-26: without it test_formations.py and test_mission_node.py started a second swarm_mission in the network of a running simulation (domain 0). Its
safety monitor saw another program that could drive the robots and held the swarm."""
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
os.environ['ROS_DOMAIN_ID'] = str(20 + os.getpid() % 30)         # runs: 0, replay: 78; another one for tests that run at the same time
os.environ['ROS_LOCALHOST_ONLY'] = '1'
