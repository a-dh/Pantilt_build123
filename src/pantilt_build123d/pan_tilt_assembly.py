"""Pan-tilt assembly, parameterised by servo.

Every dimension traces back to one of three sources, and never to a geometry
query:

  ``pan_spec`` / ``tilt_spec``   servo-derived   (servo_spec.ServoSpec)
  ``design``                     structural      (params.DesignParams)
  module constants in params     process/fastener

The two axes take **independent** specs. Earlier revisions derived servo2's
geometry from servo1's attributes, which was silently correct only while both
servos were identical; mixing sizes produced wrong geometry with no error. See
docs/spikes/servo_mixed_size_probe.py.

Where the tilt servo provides its own rear output shaft
(``ServoSpec.has_rear_shaft``), the printed counter-shaft boss, its bore and the
pressed 3 mm rod are omitted and the counter-shaft tilt plate pivots directly on
the servo. That makes the counter-shaft collinear with the drive shaft by
construction rather than by print accuracy -- which is what CLAUDE.md's
"collinear to prevent binding" requirement is guarding against.
"""

import copy

from build123d import (
    Align,
    Box,
    Cone,
    Cylinder,
    Location,
    RevoluteJoint,
    RigidJoint,
)
from build123d.geometry import Axis, Color

from pantilt_build123d.params import (
    BEARING_GROOVE_DEPTH,
    BEARING_GROOVE_WIDTH,
    BEARING_LAND_WIDTH,
    BORE_CLEARANCE,
    BOOLEAN_OVERSHOOT,
    COUNTER_ROD_D,
    COUNTER_ROD_ENGAGE,
    DEFAULTS,
    FIT_CLEARANCE,
    M2_CLEARANCE_R,
    MIN_PIVOT_ENGAGEMENT_RATIO,
    M2_SCREW_LEN,
    M2_THREAD_R,
    PLATE_T,
    POCKET_CLEARANCE,
    WALL_T,
    DesignParams,
)
from pantilt_build123d.servo_spec import SG90, ServoSpec
from pantilt_build123d.sg9_servo import SG9Servo
from pantilt_build123d.sg9_servo_horn import SG9ServoHorn, SG9ServoHornPocket

#: Margin around the horn arm envelope in the buildup block.
ARM_ENVELOPE_MARGIN = 1.0

#: Overshoot on the ear-slot cavity so the -Y opening cuts cleanly.
CAVITY_OVERSHOOT = 1.0

#: Rotation of the pan horn about the pan axis, degrees. 0 points the arm +Y
#: (the horn model's native direction); 90 points it -X.
#:
#: -X is the useful one. The tilt yoke's two plates straddle the tilt servo in
#: Y, so an arm lying along Y forces the buildup block that keys it out into one
#: plate or the other -- the shaft-side plate at -Y, or, once the arm gets long,
#: the counter-shaft plate at +Y. Turned to -X the buildup stays narrow in Y and
#: passes cleanly between both plates, and it extends into -X where nothing else
#: lives. It also carries the horn retaining screw away from the tilt servo,
#: which helps CLAUDE.md's requirement that the screw stay reachable.
PAN_HORN_ROT_DEG = 90.0


def gear_cover_clearance_cutter(cx, cy, z_bottom, z_top, radius, lead_in=0.0):
    """The bore keeping servo1's gear-cover swept volume empty.

    A plain cylinder, optionally finished with a 45 deg conical lead-in at the
    top. The part prints disc-down, so this bore is cut upward from the build
    plate and its flat ceiling is an unsupported overhang -- the largest one in
    the part set. Tapering it at 45 deg makes it self-supporting.

    ``lead_in`` is the taper height; at 45 deg it is also the radial reduction.
    Pass 0 for the original flat ceiling.
    """
    cutter = Cylinder(
        radius=radius,
        height=z_top - z_bottom,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).move(Location((cx, cy, z_bottom)))

    if lead_in > 0:
        cone = Cone(
            bottom_radius=radius,
            top_radius=max(radius - lead_in, 0.0),
            height=lead_in,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).move(Location((cx, cy, z_top)))
        cutter = cutter + cone

    return cutter


def bearing_groove_cutter(cx, cy, z_top, r_inner, r_outer, depth, land_w, groove_w):
    """Concentric relief grooves for a flat thrust-bearing face.

    Returns a cutting solid of nested annular rings, or ``None`` if the contact
    annulus is too narrow to fit even one groove between two lands.

    The pattern deliberately starts and ends on a *land*: the outermost land
    carries the tilting moment at the largest radius, which is what keeps X/Y
    wobble down (CLAUDE.md: wide-diameter bearings, radial forces off the shaft).
    Grooving right out to the rim would give away that stability for very little
    friction benefit.

    Cut this into one face only. Matching grooves on both faces would nest.
    """
    rings = None
    height = depth + BOOLEAN_OVERSHOOT
    z0 = z_top - depth

    r = r_inner + land_w
    while r + groove_w + land_w <= r_outer:
        outer = Cylinder(
            radius=r + groove_w,
            height=height,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).move(Location((cx, cy, z0)))
        inner = Cylinder(
            radius=r,
            height=height + 1,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).move(Location((cx, cy, z0 - 0.5)))
        ring = outer - inner
        rings = ring if rings is None else rings + ring
        r += groove_w + land_w

    return rings


def build_assembly(
    pan_spec: ServoSpec = SG90,
    tilt_spec: ServoSpec = SG90,
    design: DesignParams = DEFAULTS,
):
    """Build the full pan-tilt assembly.

    Args:
        pan_spec: servo driving the pan (+Z) axis.
        tilt_spec: servo driving the tilt (+Y) axis. May differ from ``pan_spec``.
        design: structural choices (yoke length, floors, plate size).

    Returns a dict so the static viewer, animate_joints.py, export_ros2.py and
    export_parts.py all share one source of geometry:

      - ``parts``: ordered name -> Part (in show() order)
      - ``pan_joint`` / ``tilt_joint``: the revolute joints
      - ``pan_rigid_joints`` / ``tilt_rigid_joints``: re-connect each frame
      - ``specs``: the specs and design params this build used
    """
    problems = pan_spec.validate() + tilt_spec.validate()
    if problems:
        raise ValueError("servo spec problems:\n  " + "\n  ".join(problems))

    servo1 = SG9Servo(spec=pan_spec, color=Color("blue"))  # pan servo

    servo2 = SG9Servo(spec=tilt_spec, color=Color("lightblue"), right_mount=False)
    servo2 = servo2.rotate(Axis.Z, 90).rotate(Axis.X, 90)  # rotate for tilting
    servo2 = servo1.horn_mount * servo2  # move up to tilting position

    # ---- Closed-form frame for servo2 ---------------------------------------
    # servo2's local axes after the two rotations:  +X -> +Z,  +Y -> -X,  +Z -> -Y.
    # It is translated in X and Z only, so its body centre stays at Y = 0 and
    # every Y below is a pure function of tilt_spec. Deriving these from a
    # bounding box would let the rear shaft (when present) perturb the bracket.
    s2_body_half_y = tilt_spec.body_height / 2  # +Y face of the body
    s2_shaft_y = -tilt_spec.shaft_top_z  # shaft tip, -Y
    s2_gear_cover_y = -tilt_spec.gear_cover_top_z  # gear cover face, -Y
    s2_width_x = tilt_spec.body_width  # X extent of the body

    # -X face of servo2 sits at the edge of servo1's gear-cover clearance bore.
    s2_cx = (
        pan_spec.shaft_center_x
        + pan_spec.gear_cover_clearance_radius
        + FIT_CLEARANCE
        + s2_width_x / 2
    )
    servo2 = servo2.move(Location((s2_cx - pan_spec.shaft_center_x, 0, 0)))

    shaft_center_x = pan_spec.shaft_center_x  # pan rotation axis X
    gear_cover_top_z = pan_spec.gear_cover_top_z
    gc_clearance_r = pan_spec.gear_cover_clearance_radius + FIT_CLEARANCE
    plate_z = pan_spec.ear_top_z  # Z of the mount-ear top face
    plate_size = design.resolve_plate_size(pan_spec)

    body_to_cut = copy.deepcopy(servo1.body)

    # Host mounting plate -- centred on pan shaft axis, body slot cut in world space
    mounting_plate_on_host = Box(
        plate_size, plate_size, PLATE_T, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    mounting_plate_on_host = mounting_plate_on_host.move(
        Location((shaft_center_x, 0, plate_z))
    )
    mounting_plate_on_host = mounting_plate_on_host - body_to_cut
    mounting_plate_on_host.color = Color("gray")

    # Pan swivel bearing -- annular, inner bore clears the servo body.
    #
    # Height is not simply PLATE_T: the *rotating* ring above it sweeps 360 deg
    # and cannot have a body-shaped slot cut in it, so it has to sit at or above
    # the servo body's top face. The static disc is what lifts it there, acting
    # as a spacer when the servo demands it.
    #
    # On an SG90 this is exactly PLATE_T and nothing changes -- but only by
    # coincidence: its ears sit 5.00 mm below the body top and two plates give
    # exactly 5.0 mm, i.e. zero margin. A servo whose ears sit lower relative to
    # its body (MG996R: 9.65 mm) would otherwise have its body pass straight
    # through the rotating ring.
    bearing_z = plate_z + PLATE_T
    bearing_h = max(PLATE_T, pan_spec.body_height / 2 - bearing_z)
    pan_static_bearing = Cylinder(
        radius=plate_size / 2,
        height=bearing_h,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    pan_static_bearing = pan_static_bearing.move(
        Location((shaft_center_x, 0, bearing_z))
    )
    inner_bore = Cylinder(
        radius=pan_spec.body_width / 2 + design.bearing_bore_clearance,
        height=bearing_h + 0.5,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    inner_bore = inner_bore.move(Location((shaft_center_x, 0, bearing_z - 0.5)))
    pan_static_bearing = pan_static_bearing - inner_bore - body_to_cut

    # Concentric relief grooves on the rubbing face. Cut into the *static* disc
    # only: the rotating face stays flat, and this disc's short first layer is a
    # safer place to lose bed-contact area than the tall bracket's.
    # The contact annulus is where both discs have material: the upper bearing's
    # bore is the larger of the two, so it sets the inner edge.
    if design.bearing_grooves:
        grooves = bearing_groove_cutter(
            shaft_center_x,
            0,
            z_top=bearing_z + bearing_h,
            r_inner=gc_clearance_r,
            r_outer=plate_size / 2,
            depth=BEARING_GROOVE_DEPTH,
            land_w=BEARING_LAND_WIDTH,
            groove_w=BEARING_GROOVE_WIDTH,
        )
        if grooves is not None:
            pan_static_bearing = pan_static_bearing - grooves

    pan_static_bearing.color = Color("green")

    # Upper thrust bearing -- the rotating ring, keyed to servo1's shaft via a
    # horn arm pocket.
    upper_bearing_z = bearing_z + bearing_h
    upper_bearing_inner = Cylinder(
        radius=gc_clearance_r,
        height=PLATE_T,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).move(Location((shaft_center_x, 0, upper_bearing_z)))
    upper_bearing = Cylinder(
        radius=plate_size / 2,
        height=PLATE_T,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).move(Location((shaft_center_x, 0, upper_bearing_z)))
    upper_bearing = upper_bearing - upper_bearing_inner

    # servo2 sits on the upper bearing's top face.
    ub_top_z = upper_bearing_z + PLATE_T
    s2_bot_z = pan_spec.shaft_top_z - tilt_spec.body_length / 2
    servo2 = servo2.move(Location((0, 0, ub_top_z - s2_bot_z)))
    # World Z of servo2's -Z bbox face, i.e. its local -X end.
    s2_min_z = ub_top_z

    # ---- Pan horn and its buildup block -------------------------------------
    pan_horn_spec = pan_spec.horn
    _horn = SG9ServoHorn(spec=pan_horn_spec).rotate(Axis.Z, PAN_HORN_ROT_DEG)
    horn_arm_thickness = pan_horn_spec.arm_thickness
    horn_arm_width = pan_horn_spec.arm_width
    horn_arm_length = pan_horn_spec.arm_length
    horn_hub_height = pan_horn_spec.hub_height
    arm_screw_y = pan_horn_spec.arm_hole_positions[-1]  # outermost hole
    horn = _horn.move(Location((shaft_center_x, 0, gear_cover_top_z)))
    horn.color = Color("lightgray")

    buildup_bottom = upper_bearing_z + PLATE_T
    buildup_top = gear_cover_top_z + horn_hub_height
    buildup_height = buildup_top - buildup_bottom

    # Asymmetric in Y, following the horn. The horn model is single-arm (+Y),
    # and so is the pocket cut from this block, so a symmetric block leaves the
    # whole -Y half as solid material with nothing in it. Dropping it lowers the
    # panned centre of gravity (CLAUDE.md priority 1), shrinks the footprint
    # (priority 2), and clears the side the tilt yoke plate sits on -- servo2's
    # output points -Y, so that is exactly where the yoke needs room.
    _buildup_fwd_y = horn_arm_length + horn_arm_width / 2 + ARM_ENVELOPE_MARGIN
    _buildup_back_y = (
        pan_horn_spec.hub_outer_radius + POCKET_CLEARANCE + WALL_T
    )  # just enough to wrap the hub pocket
    buildup = Box(
        _buildup_back_y + _buildup_fwd_y,
        design.buildup_width(pan_horn_spec),
        buildup_height,
        align=(Align.MIN, Align.CENTER, Align.MIN),
    )
    buildup = buildup.move(
        Location((shaft_center_x - _buildup_fwd_y, 0, buildup_bottom))
    )

    horn_pocket = SG9ServoHornPocket(
        SG9ServoHorn(spec=pan_horn_spec), clearance=POCKET_CLEARANCE, extra_depth=0.2
    )
    horn_pocket = horn_pocket.rotate(Axis.Z, PAN_HORN_ROT_DEG).move(
        Location((shaft_center_x, 0, gear_cover_top_z))
    )

    arm_screw_hole = Cylinder(
        radius=M2_CLEARANCE_R,
        height=buildup_height + 1,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    arm_screw_hole = arm_screw_hole.move(
        Location((shaft_center_x - arm_screw_y, 0, buildup_bottom - 0.5))
    )

    # Taper height: run in from the bore radius to the horn pocket radius, so the
    # cone blends into the pocket already above it rather than leaving a fresh
    # flat ledge. Clamp to the material actually there -- on a large servo the
    # 45 deg run would otherwise punch out through the top of the buildup.
    gc_ceiling_z = gear_cover_top_z + BOOLEAN_OVERSHOOT
    if design.gear_cover_lead_in:
        gc_lead_in = gc_clearance_r - (pan_horn_spec.hub_outer_radius + POCKET_CLEARANCE)
        gc_lead_in = max(0.0, min(gc_lead_in, buildup_top - gc_ceiling_z))
    else:
        gc_lead_in = 0.0

    gear_cover_clearance = gear_cover_clearance_cutter(
        shaft_center_x,
        0,
        z_bottom=buildup_bottom,
        z_top=gc_ceiling_z,
        radius=gc_clearance_r,
        lead_in=gc_lead_in,
    )

    buildup = buildup - horn_pocket - arm_screw_hole - gear_cover_clearance
    upper_bearing = upper_bearing + buildup
    upper_bearing.color = Color("yellow")

    # ---- servo2 bracket: C-clamp around the ear tab only ---------------------
    # Sits on the servo2 body top; open at -Y so the ear slides in from below.
    # All ear geometry now comes from tilt_spec, not from the pan servo.
    ear_hole_z = s2_min_z + tilt_spec.body_length + tilt_spec.ear_hole_offset
    ear_top_y = -tilt_spec.ear_center_z + tilt_spec.ear_thickness / 2
    ear_bot_z = ear_hole_z - tilt_spec.ear_length / 2  # = servo2 body top
    ear_top_z = ear_hole_z + tilt_spec.ear_length / 2

    b_min_y = ear_top_y  # bracket open at -Y
    b_max_y = s2_body_half_y + WALL_T  # +Y wall outer face
    b_min_z = buildup_bottom
    b_max_z = ear_hole_z + WALL_T  # cap top = screw centre + wall
    b_cap_max_y = b_min_y + M2_SCREW_LEN + WALL_T
    cap_z_start = ear_bot_z + FIT_CLEARANCE

    outer_lower = Box(
        s2_width_x + 2 * WALL_T,
        b_max_y - b_min_y,
        cap_z_start - b_min_z,
        align=(Align.CENTER, Align.MIN, Align.MIN),
    ).move(Location((s2_cx, b_min_y, b_min_z)))

    outer_cap = Box(
        s2_width_x + 2 * WALL_T,
        b_cap_max_y - b_min_y,
        b_max_z - cap_z_start,
        align=(Align.CENTER, Align.MIN, Align.MIN),
    ).move(Location((s2_cx, b_min_y, cap_z_start)))

    # ---- Counter-shaft: printed boss + rod, or the servo's own rear shaft ----
    shaft_axis_z = s2_min_z + tilt_spec.shaft_center_x + tilt_spec.body_length / 2

    has_rear_shaft = tilt_spec.has_rear_shaft
    pivot_d = (
        (tilt_spec.rear_shaft_diameter or tilt_spec.shaft_diameter)
        if has_rear_shaft
        else COUNTER_ROD_D
    )
    tilt_plate_y = horn_arm_thickness + FIT_CLEARANCE + WALL_T

    outer = outer_lower + outer_cap
    rod_bore = None
    rod2 = None

    if has_rear_shaft:
        # The servo supplies the counter-shaft. No boss, no bore, no rod; the
        # counter plate rides straight on the servo's rear output.
        # Dropping the boss does NOT mean dropping the hole. The rear shaft
        # still has to cross the bracket's +Y wall, so that wall needs a
        # clearance bore -- and the counter plate has to sit *outside* the wall,
        # not merely outside the servo body.
        rod_bore = Cylinder(
            radius=pivot_d / 2 + BORE_CLEARANCE,
            height=WALL_T + 2 * BOOLEAN_OVERSHOOT,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        rod_bore = rod_bore.rotate(Axis.X, -90)
        rod_bore = rod_bore.move(
            Location((s2_cx, b_max_y - WALL_T - BOOLEAN_OVERSHOOT, shaft_axis_z))
        )

        counter_plate_y_start = b_max_y + FIT_CLEARANCE
        shaft_tip_y = s2_body_half_y + tilt_spec.rear_shaft_length
        engagement = min(shaft_tip_y - counter_plate_y_start, tilt_plate_y)
        needed = MIN_PIVOT_ENGAGEMENT_RATIO * pivot_d
        if engagement < needed:
            required = (b_max_y - s2_body_half_y) + FIT_CLEARANCE + needed
            raise ValueError(
                f"{tilt_spec.name}: the rear shaft protrudes "
                f"{tilt_spec.rear_shaft_length:.1f} mm, which reaches the counter "
                f"plate by only {engagement:.2f} mm -- under the "
                f"{MIN_PIVOT_ENGAGEMENT_RATIO:g}x{pivot_d:g} = {needed:.2f} mm "
                f"minimum. It has to cross the {WALL_T:.1f} mm bracket wall first, "
                f"so it needs to protrude at least {required:.1f} mm. Measure the "
                f"real shaft, or thin the bracket wall at the counter-shaft."
            )
    else:
        boss_r = COUNTER_ROD_D / 2 + WALL_T
        boss_len = COUNTER_ROD_ENGAGE - WALL_T
        boss = Cylinder(
            radius=boss_r, height=boss_len, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        boss = boss.rotate(Axis.X, -90)  # axis in +Y
        boss = boss.move(Location((s2_cx, b_max_y, shaft_axis_z)))

        rod_bore = Cylinder(
            radius=COUNTER_ROD_D / 2,
            height=boss_len + WALL_T + BOOLEAN_OVERSHOOT,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        rod_bore = rod_bore.rotate(Axis.X, -90)
        rod_bore = rod_bore.move(
            Location((s2_cx, b_max_y - WALL_T - BOOLEAN_OVERSHOOT / 2, shaft_axis_z))
        )

        outer = outer + boss
        counter_plate_y_start = b_max_y + boss_len

    # Ear slot cavity: hollows the lower section except the +/-X and +Y walls
    cav_y = b_max_y - b_min_y - WALL_T + CAVITY_OVERSHOOT
    cavity = Box(
        s2_width_x + 2 * FIT_CLEARANCE,
        cav_y,
        cap_z_start - b_min_z,
        align=(Align.CENTER, Align.MIN, Align.MIN),
    ).move(Location((s2_cx, b_min_y - CAVITY_OVERSHOOT, b_min_z)))

    screw_y_span = b_cap_max_y - b_min_y + 2
    screw_hole = Cylinder(
        radius=M2_THREAD_R,
        height=screw_y_span,
        align=(Align.CENTER, Align.CENTER, Align.CENTER),
    )
    screw_hole = screw_hole.rotate(Axis.X, 90)
    screw_hole = screw_hole.move(
        Location((s2_cx, (b_min_y + b_cap_max_y) / 2, ear_hole_z))
    )

    # The bracket rotates with the upper bearing, so it needs the same
    # gear-cover clearance bore (CLAUDE.md: swept volume must stay empty).
    gc_clearance = gear_cover_clearance_cutter(
        shaft_center_x,
        0,
        z_bottom=b_min_z,
        z_top=gc_ceiling_z,
        radius=gc_clearance_r,
        lead_in=gc_lead_in,
    )

    servo2_bracket = outer - cavity - screw_hole - gc_clearance
    if rod_bore is not None:
        servo2_bracket = servo2_bracket - rod_bore

    # Co-printed single piece: upper pan swivel bearing + tilt bracket
    upper_pan_bracket = upper_bearing + servo2_bracket
    upper_pan_bracket.color = Color("yellow")

    # ---- Tilt yoke -----------------------------------------------------------
    tilt_horn_spec = tilt_spec.horn
    yoke_h = design.yoke_height(tilt_horn_spec)
    yoke_len = design.yoke_length

    if not has_rear_shaft:
        rod2 = Cylinder(
            radius=COUNTER_ROD_D / 2,
            height=(counter_plate_y_start + tilt_plate_y + 0.5)
            - (s2_body_half_y + BOOLEAN_OVERSHOOT),
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        rod2 = rod2.rotate(Axis.X, -90)  # axis in +Y
        rod2 = rod2.move(
            Location((s2_cx, s2_body_half_y + BOOLEAN_OVERSHOOT, shaft_axis_z))
        )
        rod2.color = Color("silver")

    # servo2 horn: hub points in -Y (servo2 shaft direction), arm extends in -X
    horn2 = SG9ServoHorn(spec=tilt_horn_spec)
    horn2 = horn2.rotate(Axis.X, 90)  # hub -> -Y, arm -> +Z
    horn2 = horn2.rotate(Axis.Y, -90)  # arm -> -X horizontal
    horn2 = horn2.move(Location((s2_cx, s2_gear_cover_y, shaft_axis_z)))
    horn2.color = Color("lightgray")

    horn_arm_neg_y = s2_gear_cover_y - tilt_horn_spec.hub_height  # -Y face of arm

    tb_x_max = s2_cx + tilt_horn_spec.hub_outer_radius + design.shaft_end_margin

    # Adapt the yoke's -X reach so it clears the pan horn's keying block.
    #
    # The two only compete where they share Z. With servos of similar size the
    # block tops out below the yoke and nothing is clipped -- yoke_length stays
    # the payload-driven number it is meant to be. A tall pan servo with a short
    # tilt servo brings them into the same band: the pan horn stack rises with
    # the pan servo's gear cover and hub, while the tilt axis sits low because
    # the tilt servo is small. Then the yoke has to stop short of the block.
    _yoke_top_z = shaft_axis_z + yoke_h / 2
    _yoke_bot_z = shaft_axis_z - yoke_h / 2
    _z_overlap = min(buildup_top, _yoke_top_z) - max(buildup_bottom, _yoke_bot_z)
    if _z_overlap > 0:
        _x_limit = shaft_center_x + _buildup_back_y + FIT_CLEARANCE
        _clearing_len = tb_x_max - _x_limit
        # ...but the shaft-side plate still has to contain the tilt horn pocket.
        _pocket_len = (
            tilt_horn_spec.hub_outer_radius
            + design.shaft_end_margin
            + tilt_horn_spec.arm_length
            + tilt_horn_spec.arm_width / 2
            + POCKET_CLEARANCE
        )
        if _clearing_len < _pocket_len:
            raise ValueError(
                f"pan {pan_spec.name} + tilt {tilt_spec.name}: the tilt yoke "
                f"cannot both clear the pan horn block and hold the tilt horn. "
                f"They overlap {_z_overlap:.2f} mm in Z (block top "
                f"{buildup_top:.2f}, yoke bottom {_yoke_bot_z:.2f}), so the yoke "
                f"must stop at X={_x_limit:.2f}, leaving {_clearing_len:.2f} mm "
                f"-- but the tilt horn pocket needs {_pocket_len:.2f} mm. A tall "
                f"pan servo raises its horn stack while a short tilt servo keeps "
                f"the tilt axis low; pair servos of more similar height."
            )
        yoke_len = min(yoke_len, _clearing_len)

    tb_x_min = tb_x_max - yoke_len

    # Shaft-side tilt plate: receives the servo2 horn arm in a -Y-face pocket
    tilt_plate = Box(
        yoke_len, tilt_plate_y, yoke_h, align=(Align.MIN, Align.MIN, Align.CENTER)
    )
    tilt_plate = tilt_plate.move(Location((tb_x_min, horn_arm_neg_y, shaft_axis_z)))

    arm_pocket = SG9ServoHornPocket(
        SG9ServoHorn(spec=tilt_horn_spec), clearance=POCKET_CLEARANCE, extra_depth=0.4
    )
    arm_pocket = arm_pocket.rotate(Axis.X, 90)
    arm_pocket = arm_pocket.rotate(Axis.Y, -90)
    arm_pocket = arm_pocket.move(Location((s2_cx, s2_gear_cover_y, shaft_axis_z)))

    tilt_plate = tilt_plate - arm_pocket

    # Counter-shaft tilt plate: mirrors tilt_plate on the +Y side
    tilt_plate2 = Box(
        yoke_len, tilt_plate_y, yoke_h, align=(Align.MIN, Align.MIN, Align.CENTER)
    )
    tilt_plate2 = tilt_plate2.move(
        Location((tb_x_min, counter_plate_y_start, shaft_axis_z))
    )

    pivot_bore = Cylinder(
        radius=pivot_d / 2 + BORE_CLEARANCE,
        height=tilt_plate_y + 1.0,
        align=(Align.CENTER, Align.CENTER, Align.CENTER),
    )
    pivot_bore = pivot_bore.rotate(Axis.X, 90)  # bore axis in +Y
    pivot_bore = pivot_bore.move(
        Location((s2_cx, counter_plate_y_start + tilt_plate_y / 2, shaft_axis_z))
    )
    tilt_plate2 = tilt_plate2 - pivot_bore

    # -X end plate joins the two tilt plates into a U-yoke
    tilt_end_plate = Box(
        tilt_plate_y,
        counter_plate_y_start + tilt_plate_y - horn_arm_neg_y,
        yoke_h,
        align=(Align.MIN, Align.MIN, Align.CENTER),
    )
    tilt_end_plate = tilt_end_plate.move(
        Location((tb_x_min, horn_arm_neg_y, shaft_axis_z))
    )

    tilt_yoke = tilt_plate + tilt_plate2 + tilt_end_plate
    tilt_yoke.color = Color("cyan")

    # ---- Kinematic joints ----------------------------------------------------
    # Pan: servo1's shaft turns everything above the pan bearing about +Z.
    # Tilt: servo2's shaft turns the yoke (and servo2's own horn) about +Y. The
    # tilt joint rides on servo2 (itself a pan part), so the tilt parts inherit
    # the pan rotation automatically.
    #
    # Each driven part gets a RigidJoint anchored at its revolute joint's own
    # world frame, which guarantees connect_to(angle=0) is a no-op.
    pan_axis = Axis(servo1.horn_mount.position, (0, 0, 1))
    pan_joint = RevoluteJoint(
        "pan_shaft", to_part=servo1, axis=pan_axis, angular_range=(-360, 360)
    )
    pan_parts = {
        "upper_pan_bracket": upper_pan_bracket,
        "tilt_servo": servo2,
        "pan_horn": horn,
    }
    if rod2 is not None:
        pan_parts["counter_shaft_rod"] = rod2
    pan_rigid_joints = []
    for name, part in pan_parts.items():
        rj = RigidJoint(f"{name}_pan", to_part=part, joint_location=pan_joint.location)
        pan_joint.connect_to(rj, angle=0)
        pan_rigid_joints.append(rj)

    tilt_axis = Axis((s2_cx, s2_shaft_y, shaft_axis_z), (0, 1, 0))
    tilt_joint = RevoluteJoint(
        "tilt_shaft", to_part=servo2, axis=tilt_axis, angular_range=(-90, 90)
    )
    tilt_parts = {"tilt_yoke": tilt_yoke, "tilt_horn": horn2}
    tilt_rigid_joints = []
    for name, part in tilt_parts.items():
        rj = RigidJoint(f"{name}_tilt", to_part=part, joint_location=tilt_joint.location)
        tilt_joint.connect_to(rj, angle=0)
        tilt_rigid_joints.append(rj)

    parts = {
        "pan_servo": servo1,
        "tilt_servo": servo2,
        "host_plate": mounting_plate_on_host,
        "pan_static_bearing": pan_static_bearing,
        "upper_pan_bracket": upper_pan_bracket,
        "pan_horn": horn,
    }
    if rod2 is not None:
        parts["counter_shaft_rod"] = rod2
    parts["tilt_horn"] = horn2
    parts["tilt_yoke"] = tilt_yoke

    return {
        "parts": parts,
        "pan_joint": pan_joint,
        "tilt_joint": tilt_joint,
        # Re-connect these each animation frame: pan first, then tilt.
        "pan_rigid_joints": pan_rigid_joints,
        "tilt_rigid_joints": tilt_rigid_joints,
        "specs": {"pan": pan_spec, "tilt": tilt_spec, "design": design},
        # Effective -X reach after any clearance clipping; equals
        # design.yoke_length unless the pan horn block forced it shorter.
        "yoke_length": yoke_len,
    }


if __name__ == "__main__":
    from ocp_vscode import show
    from ocp_vscode.config import Camera

    assembly = build_assembly()
    parts = assembly["parts"]
    show(*parts.values(), names=list(parts.keys()), reset_camera=Camera.KEEP)
