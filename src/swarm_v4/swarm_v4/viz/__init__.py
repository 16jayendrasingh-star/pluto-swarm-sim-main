"""Drawing helpers shared by the PyBullet window and the RViz marker node (no ROS, no PyBullet imports here).

  palette.py   one colour per drone, plus the darker shade used for the desired (commanded) path
  trails.py    TrailBuffer: a bounded polyline that only grows when the point moved far enough
"""
