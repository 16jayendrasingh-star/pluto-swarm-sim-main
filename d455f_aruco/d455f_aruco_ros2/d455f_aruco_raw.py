#!/usr/bin/env python3
"""Run the D455f tracker with accepted measurements and no Kalman filter."""
from d455f_aruco_swarm import main


if __name__ == '__main__':
    raise SystemExit(main(output_mode='raw'))
