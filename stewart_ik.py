"""
Stewart-platform (hexapod) inverse kinematics.

Given a desired 6DOF pose (surge, sway, heave, roll, pitch, yaw) this computes
the six strut lengths needed to reach it.

Geometry values below are the platform's own calibrated FlyPT Mover rig
config (NewMSFS2024_Hexapod.Mover), not a guess: base radius = top radius =
600 mm, hinge angles = 20/40/140/160/260/280 deg, neutral strut length =
710 mm, strut range = 610-810 mm (200 mm stroke).

Confirmed directly against real hardware photos (close-up of one actuator
pair) and the user's own sketch: the platform ring is mounted rotated 60deg
from the base ring (not "in phase" as an earlier reading of the vendor text
assumed), and each strut runs from a base hinge to the *nearest* platform
hinge - no crossing. This is the classic alternating/zigzag Stewart-platform
wiring: each strut's platform end sits in a close pair with its neighbor's
platform end (narrow gap, near the platform - matches the photo, where the
two motor housings sit close together up top), while their base ends land on
two *different* base pairs (wide gap, near the base - matches the photo's
splayed-out base brackets). NEUTRAL_HEIGHT_MM is solved (not assumed) so the
neutral strut length still comes out to the vendor-given 710mm.
"""
import math

import numpy as np
from scipy.optimize import least_squares

BASE_RADIUS_MM = 600.0
PLATFORM_RADIUS_MM = 600.0
HINGE_ANGLES_DEG = [20, 40, 140, 160, 260, 280]
PLATFORM_ROTATION_DEG = 60.0  # fixed assembly rotation of the platform ring vs the base ring
NEUTRAL_STRUT_LENGTH_MM = 710.0
STRUT_MIN_MM = 610.0
STRUT_MAX_MM = 810.0


def joint_ring(radius_mm, angles_deg, z_mm=0.0):
    """Nx3 array of points spaced around a circle of the given radius.

    Used for the actual kinematic joints (radius 600mm) and, by the
    visualizer, for the larger cosmetic plate outlines - same angular
    pattern, different radius.
    """
    angles = np.radians(angles_deg)
    return np.array([[radius_mm * np.cos(a), radius_mm * np.sin(a), z_mm] for a in angles])


BASE_JOINTS = joint_ring(BASE_RADIUS_MM, HINGE_ANGLES_DEG, z_mm=0.0)
# Platform ring, rotated 60deg from the base ring, then shifted by one index
# so PLATFORM_JOINTS_LOCAL[i] is the (nearest) platform hinge that strut i
# (BASE_JOINTS[i]) attaches to - see module docstring for the wiring logic.
PLATFORM_JOINTS_LOCAL = np.roll(
    joint_ring(PLATFORM_RADIUS_MM, [a + PLATFORM_ROTATION_DEG for a in HINGE_ANGLES_DEG], z_mm=0.0),
    shift=1, axis=0,
)

# Solve the plate-separation height that keeps the neutral strut length at
# the vendor-given 710mm, given the real (non-crossed, nearest-hinge) wiring.
_PAIR_HORIZ_OFFSET_MM = np.linalg.norm(PLATFORM_JOINTS_LOCAL[0] - BASE_JOINTS[0])
NEUTRAL_HEIGHT_MM = math.sqrt(NEUTRAL_STRUT_LENGTH_MM ** 2 - _PAIR_HORIZ_OFFSET_MM ** 2)


def rotation_matrix(roll_deg, pitch_deg, yaw_deg):
    """R = Rz(yaw) @ Ry(pitch) @ Rx(roll), aircraft body-axis convention."""
    r, p, y = np.radians([roll_deg, pitch_deg, yaw_deg])
    cx, sx = np.cos(r), np.sin(r)
    cy, sy = np.cos(p), np.sin(p)
    cz, sz = np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def to_world(local_points, surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg):
    """Rigid-body transform of any Nx3 platform-local points into the base's
    world frame. Used both for the 6 joints and (by the visualizer) for the
    platform plate's cosmetic outline - it's the same rigid body."""
    center = np.array([surge_mm, sway_mm, NEUTRAL_HEIGHT_MM + heave_mm])
    R = rotation_matrix(roll_deg, pitch_deg, yaw_deg)
    return center + np.asarray(local_points) @ R.T


def platform_world_points(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg):
    """6x3 array of platform joint positions in the base's world frame."""
    return to_world(PLATFORM_JOINTS_LOCAL, surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg)


def strut_lengths(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg):
    """Return the 6 physical strut lengths (mm) for the requested pose."""
    platform_world = platform_world_points(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg)
    leg_vectors = platform_world - BASE_JOINTS
    return np.linalg.norm(leg_vectors, axis=1)


def strut_extensions_mm(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg):
    """Strut lengths mapped to 0-200mm actuator extension (0 = fully retracted)."""
    lengths = strut_lengths(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg)
    return np.clip(lengths - STRUT_MIN_MM, 0.0, STRUT_MAX_MM - STRUT_MIN_MM)


def pose_from_strut_lengths(target_lengths_mm, initial_guess=None):
    """Forward kinematics: given 6 target strut lengths (mm), solve for the
    6DOF pose (surge, sway, heave, roll, pitch, yaw) that produces them.

    There's no closed-form solution for a Stewart platform's forward
    kinematics, so this numerically fits strut_lengths(pose) to the targets
    (least squares, since not every 6-length combination is exactly
    reachable - e.g. lengths a user free-drags via sliders).
    """
    if initial_guess is None:
        initial_guess = np.zeros(6)
    target = np.asarray(target_lengths_mm, dtype=float)

    def residual(pose):
        return strut_lengths(*pose) - target

    result = least_squares(residual, initial_guess, method="lm")
    return result.x
