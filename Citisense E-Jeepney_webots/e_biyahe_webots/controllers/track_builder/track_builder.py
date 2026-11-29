"""
track_builder.py
-----------------
Runs once, on simulation start, as a Supervisor robot named "track_builder"
(no physical body of its own). It procedurally inserts the black track line
into the world: an outer rounded-square loop (4 straights + 4 real
quarter-circle arcs, each arc made of several short thin-box segments so the
curve is smooth) plus a small decorative "+" in the middle.

WHY PROCEDURAL: hand-typing dozens of rotated box translations for smooth
arcs is error-prone. Computing them in Python with sin/cos is exact and easy
to re-tune -- change OUTER, CORNER_R, or ARC_SEGMENTS below and re-launch.

IMPORTANT / HONEST LIMITATION:
The central "+" is drawn for visual parity with your Tkinter map's central
intersection, but it is NOT connected to the outer loop (there's a gap
between them) -- the robot's drivable route is the outer loop only, visiting
the four station tags in order. If you want the jeepney to actually cross
through the middle, extend CROSS_HALF_LEN below until it meets the loop
(x = +-OUTER at y=0, etc.) and add intersection/turn-decision logic to
jeepney_controller.py (see the README's "Extending the track" section).

Target Webots version: R2023b Python API (Supervisor.getRoot(),
Field.importMFNodeFromString(-1, ...)).
"""

import math
from controller import Supervisor

TIME_STEP = 16

# ---- geometry parameters (meters) ----------------------------------------
OUTER = 1.0          # half-span of the square loop: corners at (+-1, +-1)
CORNER_R = 0.2        # rounded-corner radius
LINE_WIDTH = 0.03
LINE_THICK = 0.002
LINE_Z = 0.0015       # just above the floor (floor top is at z=0) -- thin
                      # enough to read as "on the floor" visually and to
                      # ground-truth-match where the camera sensors expect
                      # the line to be, while avoiding z-fighting with the
                      # floor plane
ARC_SEGMENTS = 8       # segments per 90-degree corner -> smooth curve
CROSS_HALF_LEN = 0.55  # decorative central "+"; does NOT reach the loop
# ----------------------------------------------------------------------------

LINE_APPEARANCE = """
      PBRAppearance {
        baseColor 0.05 0.05 0.05
        roughness 0.9
        metalness 0
      }
"""


def segment_node_string(name, cx, cy, length, yaw, color_str=LINE_APPEARANCE):
    """Return VRML text for one thin black box segment, centered at (cx, cy),
    of the given length along local X, rotated by yaw radians about Z."""
    return f"""
Solid {{
  translation {cx} {cy} {LINE_Z}
  rotation 0 0 1 {yaw}
  name "{name}"
  children [
    Shape {{
      appearance {color_str}
      geometry Box {{
        size {length} {LINE_WIDTH} {LINE_THICK}
      }}
    }}
  ]
}}
"""


def add_straight(supervisor, root_children_field, name, p1, p2, idx):
    (x1, y1) = p1
    (x2, y2) = p2
    cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    length = math.hypot(x2 - x1, y2 - y1)
    yaw = math.atan2(y2 - y1, x2 - x1)
    node_str = segment_node_string(f"{name}_{idx}", cx, cy, length, yaw)
    root_children_field.importMFNodeFromString(-1, node_str)


def add_arc(supervisor, root_children_field, name, center, radius, a0, a1, n_segments):
    """Approximate a circular arc from angle a0 to a1 (radians) around
    `center` with n_segments short straight chords."""
    cx0, cy0 = center
    prev = (cx0 + radius * math.cos(a0), cy0 + radius * math.sin(a0))
    for i in range(1, n_segments + 1):
        a = a0 + (a1 - a0) * (i / n_segments)
        cur = (cx0 + radius * math.cos(a), cy0 + radius * math.sin(a))
        add_straight(supervisor, root_children_field, name, prev, cur, i)
        prev = cur


def main():
    supervisor = Supervisor()

    root = supervisor.getRoot()
    root_children = root.getField("children")

    half = OUTER - CORNER_R  # 0.8 : where straights meet the arcs

    # ---- 4 straight sides -------------------------------------------------
    add_straight(supervisor, root_children, "top",
                 (-half, OUTER), (half, OUTER), 0)
    add_straight(supervisor, root_children, "bottom",
                 (-half, -OUTER), (half, -OUTER), 0)
    add_straight(supervisor, root_children, "left",
                 (-OUTER, -half), (-OUTER, half), 0)
    add_straight(supervisor, root_children, "right",
                 (OUTER, -half), (OUTER, half), 0)

    # ---- 4 rounded corners (quarter-circle arcs), each 90 degrees ---------
    # Corner centers are inset by CORNER_R from the true square corner.
    add_arc(supervisor, root_children, "corner_TL",
            center=(-half, half), radius=CORNER_R,
            a0=math.radians(180), a1=math.radians(90),
            n_segments=ARC_SEGMENTS)
    add_arc(supervisor, root_children, "corner_TR",
            center=(half, half), radius=CORNER_R,
            a0=math.radians(0), a1=math.radians(90),
            n_segments=ARC_SEGMENTS)
    add_arc(supervisor, root_children, "corner_BL",
            center=(-half, -half), radius=CORNER_R,
            a0=math.radians(180), a1=math.radians(270),
            n_segments=ARC_SEGMENTS)
    add_arc(supervisor, root_children, "corner_BR",
            center=(half, -half), radius=CORNER_R,
            a0=math.radians(360), a1=math.radians(270),
            n_segments=ARC_SEGMENTS)

    # ---- decorative central "+" (NOT connected to the loop -- see docstring)
    add_straight(supervisor, root_children, "cross_h",
                 (-CROSS_HALF_LEN, 0), (CROSS_HALF_LEN, 0), 0)
    add_straight(supervisor, root_children, "cross_v",
                 (0, -CROSS_HALF_LEN), (0, CROSS_HALF_LEN), 0)

    print("[track_builder] Track geometry inserted.")

    # Nothing else to do -- step forever so the simulation keeps running.
    while supervisor.step(TIME_STEP) != -1:
        pass


if __name__ == "__main__":
    main()
