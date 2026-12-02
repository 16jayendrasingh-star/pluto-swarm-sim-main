#!/usr/bin/env python3
"""Run the D455f tracker with Kalman-filtered XYZ and depth."""
from d455f_aruco_swarm import main


if __name__ == '__main__':
    raise SystemExit(main(output_mode='kalman'))
