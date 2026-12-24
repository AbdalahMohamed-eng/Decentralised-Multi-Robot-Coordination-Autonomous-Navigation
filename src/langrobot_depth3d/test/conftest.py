"""Finds the packages without a build, so that the tests also run where ROS is not installed."""
import os
import sys

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(SRC, 'langrobot_depth3d'), os.path.join(SRC, 'langrobot_mapscale'), os.path.join(SRC, 'langrobot_depth3d', 'test')]
