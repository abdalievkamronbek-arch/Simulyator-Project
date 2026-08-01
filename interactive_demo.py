"""
Interactive demo: 6 sliders let you drive each actuator's extension by hand
(solved into a 6DOF pose via forward kinematics), plus buttons to play back
the existing canned animation (the sine-wave demo) instead of manual control.
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import visualize_demo as vd
from stewart_ik import (
    STRUT_MIN_MM,
    STRUT_MAX_MM,
    NEUTRAL_STRUT_LENGTH_MM,
    pose_from_strut_lengths,
)

NEUTRAL_EXTENSION_MM = NEUTRAL_STRUT_LENGTH_MM - STRUT_MIN_MM  # slider default (710mm -> 100mm)
NEUTRAL_POSE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

fig = plt.figure(figsize=(10, 9))
ax = fig.add_axes((0.05, 0.34, 0.9, 0.63), projection="3d")
ax.set_box_aspect([1, 1, 1])
ax.set_xlim(-1000, 1000)
ax.set_ylim(-1000, 1000)
ax.set_zlim(0, 950)
ax.set_xlabel("X (mm)")
ax.set_ylabel("Y (mm)")
ax.set_zlabel("Z (mm)")
ax.set_title("Stewart platform - drag an actuator, or play the sine demo")
ax.view_init(elev=18, azim=15)

ax.add_collection3d(Poly3DCollection(vd.base_plate_faces(), facecolor="0.15",
                                      edgecolor="k", linewidths=0.4))
platform_poly = Poly3DCollection(vd.platform_plate_faces(*NEUTRAL_POSE), facecolor="0.55",
                                  edgecolor="k", linewidths=0.4)
ax.add_collection3d(platform_poly)
strut_poly = Poly3DCollection(vd.strut_faces(*NEUTRAL_POSE), facecolor="0.75",
                               edgecolor="0.35", linewidths=0.2)
ax.add_collection3d(strut_poly)

state = {"pose": np.array(NEUTRAL_POSE), "anim": None}


def redraw(pose):
    platform_poly.set_verts(vd.platform_plate_faces(*pose))
    strut_poly.set_verts(vd.strut_faces(*pose))
    fig.canvas.draw_idle()


def stop_animation():
    if state["anim"] is not None:
        state["anim"].event_source.stop()
        state["anim"] = None


# --- one slider per actuator, extension 0-200mm (= 610-810mm strut length) ---
sliders = []
for i in range(6):
    sax = fig.add_axes((0.12, 0.26 - i * 0.032, 0.62, 0.02))
    slider = Slider(sax, f"Act {i + 1}", 0.0, 200.0, valinit=NEUTRAL_EXTENSION_MM, valstep=1.0)
    sliders.append(slider)


def on_slider_change(_value):
    stop_animation()
    target_lengths = np.array([STRUT_MIN_MM + s.val for s in sliders])
    state["pose"] = pose_from_strut_lengths(target_lengths, initial_guess=state["pose"])
    redraw(state["pose"])


for slider in sliders:
    slider.on_changed(on_slider_change)

# --- buttons ---
reset_btn = Button(fig.add_axes((0.80, 0.26, 0.15, 0.04)), "Reset")
sine_btn = Button(fig.add_axes((0.80, 0.20, 0.15, 0.04)), "Sine demo")
stop_btn = Button(fig.add_axes((0.80, 0.14, 0.15, 0.04)), "Stop / Manual")


def set_sliders_silently(extension_mm):
    for s in sliders:
        s.eventson = False
        s.set_val(extension_mm)
        s.eventson = True


def on_reset(_event):
    stop_animation()
    set_sliders_silently(NEUTRAL_EXTENSION_MM)
    state["pose"] = np.array(NEUTRAL_POSE)
    redraw(state["pose"])


def on_sine(_event):
    stop_animation()

    def update(frame):
        pose = vd.pose_at(frame * 0.05)
        redraw(pose)
        return platform_poly, strut_poly

    state["anim"] = FuncAnimation(fig, update, frames=2000, interval=50, blit=False)
    fig.canvas.draw_idle()


def on_stop(_event):
    stop_animation()


reset_btn.on_clicked(on_reset)
sine_btn.on_clicked(on_sine)
stop_btn.on_clicked(on_stop)


def main():
    plt.show()


if __name__ == "__main__":
    main()
