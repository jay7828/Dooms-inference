"""Controller library: registry, and the description handed to the Skill Generator agent."""
from __future__ import annotations

import numpy as np

from .axis_align import AxisAlign
from .base import Controller
from .insert import Insert
from .force import Force
from .gripper import Gripper
from .pos_align import PosAlign
from .wipe import Wipe
from .yaw_align import YawAlign

CONTROLLER_LIBRARY_DOC = """\
Controller library (all controllers run simultaneously inside a stage; stages run in order).

PosAlign(source, target, axis, offset)
  Moves the point `source` so that, along task axis `axis`, it sits `offset` metres from `target`
  (n . p_source = n . p_target + offset). `axis` is one of x, y, z (world axes; z is up).
  `source` is the point the robot moves: either eef_tcp (the gripper's fingertip centre) or an object
  keypoint that is currently held in the gripper. `target` is a static point: an object keypoint, or
  eef_tcp (= where the gripper is at the start of the stage, useful for relative moves).
  To reach a 3D position you use three PosAlign controllers (x, y, z).
  offset parameter names: o_x, o_y, o_z (metres). Positive offset = source ABOVE / beyond target.

AxisAlign(source, target, angle)
  Rotates so that the angle between the direction vectors `source` and `target` equals `angle`
  (degrees). Vectors: eef_z (direction the gripper points; the fingers point along +eef_z),
  or <keypoint>_normal (surface normal of a grounded keypoint, pointing away from the surface),
  or <A>__to__<B> (the direction from keypoint A to keypoint B, e.g. bottle_body_center__to__bottle_cap_end = the
  long axis of a bottle lying on the table; both keypoints get grounded).
  angle 180 makes them anti-parallel. To point the gripper STRAIGHT DOWN use AxisAlign(eef_z, world_z, 180): this is the
  robust choice (world_z is the exact up vector). Use <keypoint>_normal only for a genuinely tilted flat surface; the
  measured normal of a curved surface (a cylinder lying down, a ball) is unreliable. Parameter name: o_theta (degrees).

YawAlign(source, target, angle)
  Turns the gripper about the vertical so that the direction `source` (eef_y = the direction along which the
  fingers open and close) makes `angle` degrees with the horizontal edge direction `target` = <keypoint>_axis
  of that keypoint's top face, or `target` = <A>__to__<B> (any two keypoints; only its horizontal direction
  counts). angle 90 = fingers close across the edge = grasp the flat sides of a box-like
  object. Square faces are treated as 90 degree symmetric. Needed for boxy objects (cubes); NOT needed for
  round ones (bottles). Parameter name: o_yaw (degrees). Use priority 2 together with AxisAlign.

Force(axis, value)
  Guarded move: creeps along `axis` (x, y, z, or negative like -z) until a contact force of `value`
  newtons is felt at the wrist. Use it to lower something until it touches a surface.
  Parameter name: f (newtons, typically 2-5).

Insert(source, target, offset)
  Guarded insertion straight down, for putting a held object ONTO a post or INTO a hole (a ring, frame or nut over a
  peg; a peg into a hole). Lowers the HELD point `source` (the centre of the object's opening, or the tip of a peg)
  toward `target` (the top of the post / the mouth of the hole) until it is `offset` metres from it or rests on
  something (seated): slowly, never pushing hard, yielding to sideways contact, and searching sideways in a small
  spiral if it catches on the rim. `source` must be a keypoint of the grasped object; it may be away from the fingers
  (a ring held by its handle). First carry `source` to hover a few cm above `target` with PosAlign x, y, z (squared up
  with YawAlign if both are square), then use Insert in the next subtask; do not put PosAlign on the same source in
  the Insert stage. It always continues down until the object rests (seated), so the depth parameter only matters as
  a minimum. Parameter name: o_d (metres below the target, e.g. -0.2).

Gripper(action)
  action = open | close | width. `open` releases, `close` grasps whatever is between the fingers,
  `width` sets an explicit opening in metres (parameter name g). Max opening {max_width} m.

Relative moves: PosAlign(eef_tcp, eef_tcp, axis, offset) moves the gripper by `offset` along `axis` from where it is
when the stage starts (lift, retract, sideways push). With the gripper closed this is how an object is pushed.

Priorities: controllers with a smaller `priority` number take precedence (null-space projection);
use the same number for controllers that should be equally important (typically all PosAlign of a
stage share priority 1; orientation AxisAlign gets priority 2 unless orientation is critical).
Stages: `stage` 0,1,2... run one after another; a stage ends when all its controllers converged.
Use a later stage when one action must finish before another starts (e.g. open the gripper THEN retract).
"""


_FORCE_DOC_START = "Force(axis, value)"
_GRIPPER_DOC_START = "Gripper(action)"


WIPE_DOC = """\
Wipe(target, f)
  Cleans a whole AREA: presses the tool on the surface with `f` newtons and drags it back and forth until every part of
  the area has been covered, then checks the area with the camera and goes over what is left. `target` is a keypoint on
  the discoloured area itself (a stain, a spill): point at any spot that is clearly inside it. The area's full extent
  and shape are MEASURED from the image, so ONE keypoint and ONE Wipe cover all of it; never build a sweep out of
  PosAlign moves. Wipe commands x, y and z: do not put PosAlign in the same stage. Keep the tool flat with
  AxisAlign(eef_z, world_z, 180) at priority 2 in that stage. Parameter name: f (newtons, firmly: 40-50).

"""


TWO_ARM_DOC = """
TWO ARMS: every controller has a field `arm` (0 or 1): which arm moves, opens or closes. eef_tcp, eef_x, eef_y, eef_z
mean THAT arm's hand. Controllers of both arms in the same stage run at the same time (so both hands can close, lift or
move together). An arm without controllers in a stage stays where it is and keeps its grip.
- Two hands lifting one object: both grasp (same subtask or one after the other), then ONE stage with
  PosAlign(eef_tcp, eef_tcp, z, o_z) for arm 0 AND for arm 1 with the same value.
- Known point `arms_midpoint`: on the table plane (z = 0) halfway between the two bases; no need to see it.
- Handover of a long object (a tool with a handle): define one keypoint where the giving arm grips and another near
  the FREE END of the same handle where the receiving arm will grip (both on the handle, at least 7 cm apart). Steps:
  giving arm grasps and lifts; carries its held grip point to arms_midpoint (x offset about 0.06 m back toward its own
  base, z offset = the handover height) while turning the free end toward the receiving arm with
  YawAlign(<grip>__to__<free_end>, world_x, o_yaw): 0 deg points it along +x (toward arm 1), 180 deg along -x (toward
  arm 0); receiving arm moves to hover at the free-end keypoint (it travels with the held object); receiving arm
  moves in and closes; giving arm opens and, in a later stage, rises 0.15 m; the receiving arm keeps holding.
- A hand that reaches for something the other hand holds comes in slanted: AxisAlign(eef_z, reach_in_1, 0) for arm 1,
  AxisAlign(eef_z, reach_in_0, 0) for arm 0 (45 deg down and toward the other arm), instead of straight down.
"""


def controller_doc(max_width: float = 0.08, force_sensor: bool = True, tool: bool = False, arms: int = 1) -> str:
    """CONTROLLER_LIBRARY_DOC for one robot: its gripper opening, without the Force controller if it has no sensor, and
    with Wipe instead of Insert and Gripper if it carries a fixed wiping tool."""
    doc = CONTROLLER_LIBRARY_DOC
    if tool:
        a, b, c = doc.index("Insert(source, target, offset)"), doc.index(_GRIPPER_DOC_START), doc.index("Relative moves:")
        assert a < b < c
        return (doc[:a] + WIPE_DOC + doc[c:]).replace("With the gripper closed this is how an object is pushed.", "")
    if not force_sensor:
        a, b = doc.index(_FORCE_DOC_START), doc.index(_GRIPPER_DOC_START)
        doc = doc[:a] + ("Force: NOT AVAILABLE on this robot (no force sensor). Lower onto surfaces with a small PosAlign "
                         "z offset instead.\n\n") + doc[b:]
    return doc.replace("{max_width}", f"{max_width:g}") + (TWO_ARM_DOC if arms == 2 else "")


def build_controller(spec, values: dict[str, float]) -> Controller:
    """Instantiate a controller from a ControllerSpec-like object and resolved numeric parameters."""
    c = _build(spec, values)
    c.arm = getattr(spec, "arm", 0)
    return c


def _build(spec, values: dict[str, float]) -> Controller:
    t = spec.type

    def val(default=None):
        if spec.param is None:
            if default is None:
                raise ValueError(f"{t} needs a parameter")
            return default
        return values[spec.param]

    if t == "PosAlign":
        return PosAlign(spec.source, spec.target, spec.axis or "z", val(0.0), spec.priority, spec.stage)
    if t == "AxisAlign":
        return AxisAlign(spec.source, spec.target, np.deg2rad(val(180.0)), spec.priority, spec.stage)
    if t == "YawAlign":
        return YawAlign(spec.source, spec.target, np.deg2rad(val(90.0)), spec.priority, spec.stage)
    if t == "Force":
        return Force(spec.axis or "-z", val(3.0), spec.priority, spec.stage)
    if t == "Insert":
        return Insert(spec.source, spec.target, val(0.0), spec.priority, spec.stage)
    if t == "Wipe":
        return Wipe(spec.target, val(10.0), spec.priority, spec.stage)
    if t == "Gripper":
        width = values.get(spec.param) if spec.param else None
        return Gripper(spec.action or "open", width, spec.priority, spec.stage)
    raise ValueError(f"unknown controller type {t}")


NON_KEYPOINT_NAMES = {"eef_tcp", "eef_x", "eef_y", "eef_z", "eef_x_axis", "eef_y_axis", "eef_z_axis",
                      "world_x", "world_y", "world_z", "x", "y", "z", "reach_in_0", "reach_in_1"}
VECTOR_SUFFIXES = ("_normal", "_norm", "_axis")


def keypoint_of(name: str | None) -> str | None:
    """Object keypoint a symbolic point/vector name refers to (None for built-in eef/world names)."""
    if not name or name in NON_KEYPOINT_NAMES:
        return None
    for suf in VECTOR_SUFFIXES:
        if name.endswith(suf):
            return name[: -len(suf)]
    return name


TO = "__to__"


def keypoints_in(name: str | None) -> list[str]:
    """Object keypoints a point/vector name depends on. `A__to__B` (direction from keypoint A to keypoint B)
    depends on both."""
    if not name or name in NON_KEYPOINT_NAMES:
        return []
    if TO in name:
        a, b = name.split(TO, 1)
        return [k for k in (keypoint_of(a), keypoint_of(b)) if k]
    k = keypoint_of(name)
    return [k] if k else []


def referenced_keypoints(controllers) -> list[str]:
    seen: list[str] = []
    for c in controllers:
        for n in (c.source, c.target):
            for k in keypoints_in(n):
                if k not in seen:
                    seen.append(k)
    return seen
