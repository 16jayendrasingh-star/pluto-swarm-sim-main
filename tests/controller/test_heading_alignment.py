"""The controller must push a drone towards its destination whichever way its nose points.

World frame: origin on the ground under the camera centre, z up from the ground (z = 0).
Yaw is the angle of the drone's nose from world +X. The planner works purely in the world frame;
SwarmController._command rotates the wanted world acceleration by the measured yaw into the body
frame before it becomes roll / pitch / throttle. These tests check that end to end, using the
plant's independent RC -> world-acceleration mapping (simulation/plant.py) as the reference.
"""
import math

import numpy as np
import pytest

from swarm_v4.controller.core import Heading, Reference, State, SwarmController
from swarm_v4.simulation.plant import rc_to_world_accel

NOW = 10.0
STAMP = NOW + 0.03
DESTINATION_OFFSET_M = 0.15
YAWS_DEG = [0, 45, 90, 135, 180, -135, -90, -30]
DIRECTIONS_DEG = [0, 60, 120, 180, 240, 300]


def command_towards(direction_rad, yaw_rad):
    """One control step for a 4-drone line where D1 must move DESTINATION_OFFSET_M along `direction_rad`."""
    states, refs, headings = {}, {}, {}
    for i in range(4):
        drone = f'D{i + 1}'
        position = np.array([(i - 1.5) * 0.8, 0.0, 0.95])
        states[drone] = State(drone, position, np.zeros(3), STAMP, NOW, 0.008)
        refs[drone] = Reference(drone, position, np.zeros(3), np.zeros(3), STAMP, NOW)
        headings[drone] = Heading(yaw_rad, NOW, NOW)
    offset = DESTINATION_OFFSET_M * np.array([math.cos(direction_rad), math.sin(direction_rad), 0.0])
    refs['D1'] = Reference('D1', refs['D1'].p + offset, np.zeros(3), np.zeros(3), STAMP, NOW)
    result = SwarmController().step(NOW, states, refs, headings)
    assert result.status == 'SAFE_CANDIDATE', result.reason
    return result.commands['D1']


@pytest.mark.parametrize('yaw_deg', YAWS_DEG)
@pytest.mark.parametrize('direction_deg', DIRECTIONS_DEG)
def test_thrust_points_at_destination_for_any_nose_direction(yaw_deg, direction_deg):
    yaw, direction = math.radians(yaw_deg), math.radians(direction_deg)
    command = command_towards(direction, yaw)
    world_accel = rc_to_world_accel(command.rc, yaw=yaw)       # what the plant would actually do
    horizontal = world_accel[:2]
    wanted = np.array([math.cos(direction), math.sin(direction)])
    assert np.linalg.norm(horizontal) > 0.2                    # a real push, not rounding noise
    assert float(horizontal @ wanted) / np.linalg.norm(horizontal) > 0.985
    assert abs(world_accel[2]) < 0.02                          # no height change was asked for


@pytest.mark.parametrize('direction_deg', DIRECTIONS_DEG)
def test_world_acceleration_does_not_depend_on_yaw(direction_deg):
    direction = math.radians(direction_deg)
    accelerations = [rc_to_world_accel(command_towards(direction, math.radians(yaw_deg)).rc,
                                       yaw=math.radians(yaw_deg)) for yaw_deg in YAWS_DEG]
    for accel in accelerations[1:]:
        assert np.allclose(accel, accelerations[0], atol=0.03)  # only RC integer rounding differs


def test_nose_towards_destination_pitches_forward():
    command = command_towards(direction_rad=math.radians(40), yaw_rad=math.radians(40))
    assert command.tilt_pitch > 0.02 and abs(command.tilt_roll) < 1e-6


def test_nose_away_from_destination_pitches_backward():
    """Nose pointing exactly opposite to the destination: fly backwards, do not turn around first."""
    command = command_towards(direction_rad=math.radians(40), yaw_rad=math.radians(40 + 180))
    assert command.tilt_pitch < -0.02 and abs(command.tilt_roll) < 1e-6
    assert command.rc[2] == 1500                                # no yaw command: heading is held


def test_destination_to_the_left_rolls_left():
    """Destination 90 degrees to the left of the nose (body +Y): pure negative roll, no pitch."""
    command = command_towards(direction_rad=math.radians(90), yaw_rad=0.0)
    assert command.tilt_roll < -0.02 and abs(command.tilt_pitch) < 1e-6
