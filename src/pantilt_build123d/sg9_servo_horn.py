from dataclasses import replace

from build123d import *
from build123d import Align, Color, Cylinder, Face, Location, Vector, Wire, extrude

from pantilt_build123d.params import POCKET_CLEARANCE, POCKET_EXTRA_DEPTH
from pantilt_build123d.servo_spec import HornSpec


class SG9ServoHorn(Part):
    """Single-arm servo horn, built from a :class:`HornSpec`.

    Despite the name this is no longer SG90-specific; the default spec
    reproduces the original geometry exactly. Pass ``spec=`` (or any legacy
    keyword) to build the horn that matches a larger servo.

    Origin at (0, 0, 0) = hub base centre, resting on the gear cover top face.
    Arm extends in +Y.  All bores are centred at X=Y=0.

    Hub bore profile (Z, bottom -> top):
      0 .. shaft_engage_depth          spline bore (hub_inner_radius)
                                        fits tightly over the shaft splines
      shaft_engage_depth .. hub_height-cup_depth
                                        narrow screw-shaft bore (center_screw_radius)
                                        sits above the physical shaft tip
      hub_height-cup_depth .. hub_height
                                        cup counterbore (screw_head_radius)
                                        receives the retaining screw head

    Arm: flat strip in +Y; its TOP face is level with the cup top (= hub_height).
         Arm bottom = hub_height - arm_thickness.

    >>> SG9ServoHorn().arm_length
    17.0
    >>> SG9ServoHorn(arm_length=21.0).arm_length
    21.0
    >>> from pantilt_build123d.servo_spec import MG996R
    >>> SG9ServoHorn(spec=MG996R.horn).hub_outer_radius
    5.5
    """

    def __init__(
        self,
        spec: HornSpec = None,
        color: Color = Color("lightgray"),
        **kwargs,
    ):
        if spec is None:
            spec = HornSpec()
        # Legacy keywords name HornSpec fields directly.
        overrides = {
            k: kwargs.pop(k) for k in list(kwargs) if k in HornSpec.__dataclass_fields__
        }
        if overrides:
            spec = replace(spec, **overrides)
        self.spec = spec

        # Public attributes retained for existing callers.
        self.hub_outer_radius = spec.hub_outer_radius
        self.hub_height = spec.hub_height
        self.shaft_engage_depth = spec.shaft_engage_depth
        self.arm_thickness = spec.arm_thickness
        self.arm_width = spec.arm_width
        self.arm_length = spec.arm_length
        self.arm_hole_positions = spec.arm_hole_positions

        hub_outer_radius = spec.hub_outer_radius
        arm_length = spec.arm_length
        arm_width = spec.arm_width
        arm_thickness = spec.arm_thickness
        hub_height = spec.hub_height

        arm_bottom_z = hub_height - arm_thickness  # arm top flush with hub/cup top

        # --- Solid bodies ---
        hub = Cylinder(
            radius=hub_outer_radius,
            height=hub_height,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )

        # Arm: tapers from full hub diameter at base to arm_width at tip, +Y.
        # Built as an extruded trapezoid plus a circular cap at the tip.
        arm_face = Face(
            Wire.make_polygon(
                [
                    Vector(-hub_outer_radius, 0, 0),
                    Vector(hub_outer_radius, 0, 0),
                    Vector(arm_width / 2, arm_length, 0),
                    Vector(-arm_width / 2, arm_length, 0),
                ]
            )
        )
        arm_body = extrude(arm_face, arm_thickness).move(
            Location((0, 0, arm_bottom_z))
        )
        arm_cap = Cylinder(
            radius=arm_width / 2,
            height=arm_thickness,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        arm_cap = arm_cap.move(Location((0, arm_length, arm_bottom_z)))
        arm = arm_body + arm_cap

        # --- Bores ---
        spline_bore = Cylinder(
            radius=spec.hub_inner_radius,
            height=spec.shaft_engage_depth + 0.1,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        spline_bore = spline_bore.move(Location((0, 0, -0.05)))

        screw_bore = Cylinder(
            radius=spec.center_screw_radius,
            height=hub_height + 1,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        screw_bore = screw_bore.move(Location((0, 0, -0.5)))

        cup = Cylinder(
            radius=spec.screw_head_radius,
            height=spec.cup_depth + 0.1,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        cup = cup.move(Location((0, 0, hub_height - spec.cup_depth - 0.05)))

        arm_holes = []
        for pos in spec.arm_hole_positions:
            hole = Cylinder(
                radius=spec.arm_hole_radius,
                height=arm_thickness + 1,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
            arm_holes.append(hole.move(Location((0, pos, arm_bottom_z - 0.5))))

        shape = hub + arm - spline_bore - screw_bore - cup
        for hole in arm_holes:
            shape -= hole

        super().__init__(shape.wrapped, **kwargs)
        self.color = color


class SG9ServoHornPocket(Part):
    """Clearance pocket matching an :class:`SG9ServoHorn`.

    The pocket is constructed from an existing horn instance and is sized to
    be a clearance volume that is larger than the horn envelope by the
    requested radial clearance. It preserves the same orientation and is
    positioned so the horn hub and the pocket hub are concentric at the origin.

    Because the pocket is derived from the horn, it tracks a servo size change
    automatically -- which matters, since these pockets are cut into two
    *printed* parts (``upper_pan_bracket`` and ``tilt_yoke``).

    Parameters:
        horn (SG9ServoHorn): The horn model to base the pocket on.
        clearance (float): Radial clearance around the horn's outer profile.
        extra_depth (float): Additional pocket depth in Z. Positive extends the
            pocket away from the servo; negative extends it toward the servo.
    """

    def __init__(
        self,
        horn: SG9ServoHorn,
        clearance: float = POCKET_CLEARANCE,
        extra_depth: float = POCKET_EXTRA_DEPTH,
        **kwargs,
    ):
        self.horn = horn
        self.clearance = clearance
        self.extra_depth = extra_depth

        hub_outer_radius = horn.hub_outer_radius
        arm_width = horn.arm_width
        arm_length = horn.arm_length
        arm_thickness = horn.arm_thickness
        hub_height = horn.hub_height

        arm_bottom_z = hub_height - arm_thickness
        extra_top = max(extra_depth, 0)
        extra_bottom = max(-extra_depth, 0)
        pocket_height = arm_thickness + extra_top + extra_bottom
        pocket_z = arm_bottom_z - extra_bottom

        arm_face = Face(
            Wire.make_polygon(
                [
                    Vector(-hub_outer_radius - clearance, 0, 0),
                    Vector(hub_outer_radius + clearance, 0, 0),
                    Vector(arm_width / 2 + clearance, arm_length, 0),
                    Vector(-arm_width / 2 - clearance, arm_length, 0),
                ]
            )
        )
        arm_body = extrude(arm_face, pocket_height).move(Location((0, 0, pocket_z)))
        arm_cap = Cylinder(
            radius=arm_width / 2 + clearance,
            height=pocket_height,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        arm_cap = arm_cap.move(Location((0, arm_length, pocket_z)))

        hub = Cylinder(
            radius=hub_outer_radius + clearance,
            height=hub_height + extra_top + extra_bottom,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        hub = hub.move(Location((0, 0, -extra_bottom)))

        pocket = hub + arm_body + arm_cap
        pocket = horn.location * pocket

        super().__init__(pocket.wrapped, **kwargs)


if __name__ == "__main__":
    import doctest

    doctest.testmod(verbose=True)

    from ocp_vscode import show

    show(SG9ServoHorn(), names=["sg9_servo_horn"])
