#!/usr/bin/env python3
"""Measured coverage per room face from a recorded Gazebo run, merged into verify_result.json (sim_gazebo/room_verify.py).

  ros2 run sim_gazebo room_verify.py --plan room_plan.json --run run.csv --verify verify_result.json
"""
import sys

from sim_gazebo.room_verify import main

if __name__ == '__main__':
    sys.exit(main())
