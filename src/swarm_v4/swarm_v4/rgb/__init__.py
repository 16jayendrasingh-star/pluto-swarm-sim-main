"""RGB-only (monocular camera, e.g. Logitech C920) perception + estimation, kept separate from the RGB-D pipeline.

  rgb.estimator   ray + range + barometer fusion filter (replaces the RGB-D height/xy fusion for RGB cameras)
  rgb.perception  ArUco -> pixel ray + marker-size range (no depth image)

Nothing in here is imported by the RGB-D nodes, and nothing here edits state_layer/ (the RGB-D estimator).
"""
