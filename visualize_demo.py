"""
3D visualization that mirrors the real hardware's look: solid hexagonal
base/platform plates and thick cylindrical struts, driven live by the same
stewart_ik math used to talk to the real controller.

Plate proportions come from the mechanical drawing "1200mm 6dof platform
motion.pdf": the base footprint (1724x1493mm bounding box) turns out to be
the same paired-hinge hexagon shape as the 600mm kinematic joint circle,
uniformly scaled ~1.53x (1724/1127.6 = 1493/976.6 = 1.529, where 1127.6x976.6
is the bounding box of the raw 600mm joint ring) - so the base plate below
uses that same scaled shape. The platform plate sits close to the joint
circle itself.
"""
import math

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from stewart_ik import (
    BASE_JOINTS,
    HINGE_ANGLES_DEG,
    PLATFORM_ROTATION_DEG,
    joint_ring,
    to_world,
    platform_world_points,
)

BASE_PLATE_RADIUS_MM = 918.0
PLATFORM_PLATE_RADIUS_MM = 700.0
PLATE_THICKNESS_MM = 35.0
STRUT_RADIUS_MM = 22.0

BASE_PLATE_HULL = joint_ring(BASE_PLATE_RADIUS_MM, HINGE_ANGLES_DEG)

# The outer plate is bigger than the actual joint circle but shares its
# phase - confirmed against real hardware photos, the platform ring (and its
# plate) sits rotated 60deg from the base ring, same as stewart_ik.PLATFORM_JOINTS_LOCAL.
PLATFORM_PLATE_HULL_LOCAL = joint_ring(
    PLATFORM_PLATE_RADIUS_MM, [a + PLATFORM_ROTATION_DEG for a in HINGE_ANGLES_DEG]
)


def pose_at(t):
    roll = 8.0 * math.sin(t * 0.7)
    pitch = 6.0 * math.sin(t * 0.5 + 1.0)
    heave = 15.0 * math.sin(t * 0.9)
    return 0.0, 0.0, heave, roll, pitch, 0.0


def _hex_prism_faces(hull_top, hull_bottom):
    """Top face, bottom face, and side quads for a hexagonal prism."""
    n = len(hull_top)
    faces = [list(hull_top), list(hull_bottom[::-1])]
    for i in range(n):
        j = (i + 1) % n
        faces.append([hull_top[i], hull_top[j], hull_bottom[j], hull_bottom[i]])
    return faces


def _cylinder_faces(p0, p1, radius, n=14):
    """Side-wall quads of a cylinder running from 3D point p0 to p1."""
    p0, p1 = np.asarray(p0, dtype=float), np.asarray(p1, dtype=float)
    axis = p1 - p0
    length = np.linalg.norm(axis)
    if length < 1e-6:
        return []
    axis_dir = axis / length
    arbitrary = np.array([1.0, 0.0, 0.0]) if abs(axis_dir[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(axis_dir, arbitrary)
    u /= np.linalg.norm(u)
    v = np.cross(axis_dir, u)
    thetas = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring0 = [p0 + radius * (math.cos(t) * u + math.sin(t) * v) for t in thetas]
    ring1 = [p1 + radius * (math.cos(t) * u + math.sin(t) * v) for t in thetas]
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces.append([ring0[i], ring0[j], ring1[j], ring1[i]])
    return faces


def base_plate_faces():
    top = BASE_PLATE_HULL + np.array([0, 0, PLATE_THICKNESS_MM / 2])
    bottom = BASE_PLATE_HULL + np.array([0, 0, -PLATE_THICKNESS_MM / 2])
    return _hex_prism_faces(top, bottom)


def platform_plate_faces(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg):
    top_local = PLATFORM_PLATE_HULL_LOCAL + np.array([0, 0, PLATE_THICKNESS_MM / 2])
    bottom_local = PLATFORM_PLATE_HULL_LOCAL + np.array([0, 0, -PLATE_THICKNESS_MM / 2])
    top = to_world(top_local, surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg)
    bottom = to_world(bottom_local, surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg)
    return _hex_prism_faces(top, bottom)


def strut_faces(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg):
    pts = platform_world_points(surge_mm, sway_mm, heave_mm, roll_deg, pitch_deg, yaw_deg)
    faces = []
    for i in range(6):
        faces += _cylinder_faces(BASE_JOINTS[i], pts[i], STRUT_RADIUS_MM)
    return faces


def main():
    fig = plt.figure(figsize=(7, 7))
    ax = fig.add_subplot(projection="3d")
    ax.set_box_aspect([1, 1, 1])
    ax.set_xlim(-1000, 1000)
    ax.set_ylim(-1000, 1000)
    ax.set_zlim(0, 950)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")
    ax.set_title("Stewart platform - live demo (proportioned from real hardware)")
    ax.view_init(elev=22, azim=-55)

    base_poly = Poly3DCollection(base_plate_faces(), facecolor="0.15", edgecolor="k",
                                  linewidths=0.4)
    ax.add_collection3d(base_poly)

    platform_poly = Poly3DCollection(platform_plate_faces(*pose_at(0.0)), facecolor="0.55",
                                      edgecolor="k", linewidths=0.4)
    ax.add_collection3d(platform_poly)

    strut_poly = Poly3DCollection(strut_faces(*pose_at(0.0)), facecolor="0.75",
                                   edgecolor="0.35", linewidths=0.2)
    ax.add_collection3d(strut_poly)

    def update(frame):
        pose = pose_at(frame * 0.05)
        platform_poly.set_verts(platform_plate_faces(*pose))
        strut_poly.set_verts(strut_faces(*pose))
        return platform_poly, strut_poly

    anim = FuncAnimation(fig, update, frames=2000, interval=50, blit=False)
    plt.show()
    return anim  # keep a reference alive


if __name__ == "__main__":
    main()
