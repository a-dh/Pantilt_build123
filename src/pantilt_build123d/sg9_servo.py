from build123d import *

from pantilt_build123d.params import M2_THREAD_R
from pantilt_build123d.servo_spec import SG90, ServoSpec

# Legacy keyword -> ServoSpec field. Callers that predate ServoSpec keep working:
# SG9Servo(servo_length=40.7) builds a spec with body_length overridden.
_LEGACY_KWARGS = {
    "servo_length": "body_length",
    "servo_width": "body_width",
    "servo_height": "body_height",
    "cover_length": "cover_length",
    "cover_height": "cover_height",
    "shaft_diameter": "shaft_diameter",
    "shaft_height": "shaft_height",
    "spline_teeth": "spline_teeth",
    "spline_depth": "spline_depth",
    "ear_thickness": "ear_thickness",
    "ear_height_pos": "ear_height_pos",
    "ear_hole_dia": "ear_hole_dia",
    "ear_hole_offset": "ear_hole_offset",
    "cable_pitch": "cable_pitch",
    "cable_conductor_dia": "cable_conductor_dia",
    "cable_stub_length": "cable_stub_length",
}


class SG9Servo(Part):
    """A hobby-class servo, built from a :class:`ServoSpec`.

    Despite the name this is no longer SG90-specific — pass any spec from
    :mod:`pantilt_build123d.servo_spec`. The default reproduces the original
    SG90 geometry exactly.

    Doctests:

    >>> servo = SG9Servo()
    >>> servo.width
    12.0
    >>> lefty = SG9Servo(left_mount=True, right_mount=False)
    >>> lefty.left_mount is not None
    True
    >>> lefty.right_mount is None
    True
    >>> righty = SG9Servo(left_mount=False, right_mount=True)
    >>> righty.left_mount is None
    True
    >>> righty.right_mount is not None
    True
    >>> both = SG9Servo(left_mount=True, right_mount=True)
    >>> both.left_mount is not None and both.right_mount is not None
    True

    Legacy keyword arguments still select geometry:

    >>> SG9Servo(servo_length=40.7).length
    40.7

    So does a spec:

    >>> from pantilt_build123d.servo_spec import MG996R
    >>> SG9Servo(spec=MG996R).width
    19.7
    """

    def __init__(
        self,
        spec: ServoSpec = SG90,
        color=Color("lightgray"),
        left_mount=True,
        right_mount=True,
        **kwargs,
    ):
        # Fold any legacy dimension kwargs into the spec.
        overrides = {
            _LEGACY_KWARGS[k]: kwargs.pop(k)
            for k in list(kwargs)
            if k in _LEGACY_KWARGS
        }
        if overrides:
            from dataclasses import replace

            spec = replace(spec, **overrides)
        self.spec = spec

        # --- Closed-form geometry, all from the spec -------------------------
        servo_length = spec.body_length
        servo_width = spec.body_width
        servo_height = spec.body_height
        cover_height = spec.cover_height
        shaft_height = spec.shaft_height

        # Public attributes retained for existing callers.
        self.width = servo_width
        self.body_height = servo_height  # do not interfere with Part.height
        self.length = servo_length
        self.gear_cover_height = cover_height
        self.gear_cover_clearance_radius = spec.gear_cover_clearance_radius

        # --- Body ---
        self.body = Box(servo_length, servo_width, servo_height)

        # --- Shaft and splines ---
        shaft_center_x = spec.shaft_center_x
        shaft_base = Cylinder(radius=spec.shaft_diameter / 2, height=shaft_height)
        shaft_base = Pos(
            shaft_center_x, 0, servo_height / 2 + shaft_height / 2
        ) * shaft_base

        # Reference point for mounting horns: the shaft tip.
        self.horn_mount = Location((shaft_center_x, 0, spec.shaft_top_z))

        # Retaining screw bore, centred on the shaft tip. Previously derived by
        # querying the shaft's top face; the closed form is the same point.
        screw_hole = Pos(shaft_center_x, 0, spec.shaft_top_z) * Cylinder(
            radius=M2_THREAD_R, height=shaft_height
        )

        teeth_list = []
        for i in range(spec.spline_teeth):
            angle = i * (360 / spec.spline_teeth)
            tooth = Cylinder(radius=spec.spline_depth, height=shaft_height / 2)
            tooth = (
                Pos(shaft_center_x, 0, servo_height / 2 + 3 * shaft_height / 4)
                * Rot(0, 0, angle)
                * Pos(spec.shaft_diameter / 2, 0, 0)
                * tooth
            )
            teeth_list.append(tooth)
        spline = Compound(teeth_list)

        # --- Gear covers ---
        final_gear_cover_radius = servo_width / 2
        final_gear_cover = Cylinder(
            radius=final_gear_cover_radius, height=cover_height
        )
        self.final_gear_cover = (
            Pos(shaft_center_x, 0, servo_height / 2 + cover_height / 2)
            * final_gear_cover
        )

        pen_gear_cover_radius = servo_width / 4
        penultimate_gear_cover = Cylinder(
            radius=pen_gear_cover_radius, height=cover_height
        )
        self.penultimate_gear_cover = (
            Pos(
                shaft_center_x - servo_width / 2,
                0,
                servo_height / 2 + cover_height / 2,
            )
            * penultimate_gear_cover
        )

        # --- Rear counter-shaft (double-shaft bus servos) ---
        # Collinear with the output shaft by construction, protruding from the
        # body's -Z face. Where this exists the printed boss, its bore and the
        # pressed 3 mm rod are all unnecessary.
        if spec.has_rear_shaft:
            rear_d = spec.rear_shaft_diameter or spec.shaft_diameter
            rear_len = spec.rear_shaft_length
            self.rear_shaft = Pos(
                shaft_center_x, 0, -servo_height / 2 - rear_len / 2
            ) * Cylinder(radius=rear_d / 2, height=rear_len)
            self.rear_shaft_mount = Location(
                (shaft_center_x, 0, -servo_height / 2 - rear_len)
            )
        else:
            self.rear_shaft = None
            self.rear_shaft_mount = None

        # --- Side ears ---
        ear_length = spec.ear_length
        ear_geom = Box(ear_length, servo_width, spec.ear_thickness)
        ear_geom -= Pos(ear_length / 2 - spec.ear_hole_offset, 0, 0) * Cylinder(
            radius=spec.ear_hole_dia / 2, height=spec.ear_thickness + 1
        )

        z_pos = spec.ear_center_z
        if left_mount:
            self.left_mount = (
                Pos(servo_length / 2 + ear_length / 2, 0, z_pos) * ear_geom
            )
        else:
            self.left_mount = None

        if right_mount:
            self.right_mount = (
                Pos(-(servo_length / 2 + ear_length / 2), 0, z_pos) * ear_geom
            )
        else:
            self.right_mount = None

        self.top_of_gear_cover_face = (
            final_gear_cover.faces().filter_by(Axis.Z, 1).sort_by(Axis.Z)[-1]
        )

        # --- Cable stub: 3-conductor ribbon ---
        # Exits the shaft-end (+X) face, 2 mm up from the base bottom, centred
        # across the body width. Visualisation only; each conductor embeds 1 mm
        # into the body so the union is clean.
        cable_embed = 1.0
        cable_z = -servo_height / 2 + 2.0
        cable_face_x = servo_length / 2
        cable_conductor_len = spec.cable_stub_length + cable_embed
        cable_center_x = cable_face_x + (spec.cable_stub_length - cable_embed) / 2
        cable_conductors = []
        for offset in (-spec.cable_pitch, 0.0, spec.cable_pitch):
            conductor = Cylinder(
                radius=spec.cable_conductor_dia / 2, height=cable_conductor_len
            )
            conductor = conductor.rotate(Axis.Y, 90)  # lay the stub along +X
            conductor = Pos(cable_center_x, offset, cable_z) * conductor
            cable_conductors.append(conductor)
        self.cable = Compound(children=cable_conductors)

        # --- Assembly and finishing ---
        servo_shape = (
            self.body
            + shaft_base
            + spline
            + self.final_gear_cover
            + self.penultimate_gear_cover
            + self.left_mount
            + self.right_mount
        )
        if self.rear_shaft is not None:
            servo_shape += self.rear_shaft
        servo_shape -= screw_hole
        for conductor in cable_conductors:
            servo_shape += conductor

        super().__init__(servo_shape.wrapped, **kwargs)
        self.color = color
        self.gear_boxes_radius = final_gear_cover_radius + pen_gear_cover_radius

    def mounts(self):
        """Return the ear-tab solids, keyed by side; ``None`` where absent.

        >>> servo = SG9Servo(left_mount=True, right_mount=False)
        >>> mounts = servo.mounts()
        >>> mounts["left_mount"] is not None
        True
        >>> mounts["right_mount"] is None
        True
        >>> servo2 = SG9Servo(left_mount=False, right_mount=True)
        >>> mounts2 = servo2.mounts()
        >>> mounts2["left_mount"] is None
        True
        >>> mounts2["right_mount"] is not None
        True
        >>> servo3 = SG9Servo(left_mount=True, right_mount=True)
        >>> mounts3 = servo3.mounts()
        >>> mounts3["left_mount"] is not None and mounts3["right_mount"] is not None
        True
        """
        return {"right_mount": self.right_mount, "left_mount": self.left_mount}


if __name__ == "__main__":
    import doctest

    doctest.testmod(verbose=True)

    from ocp_vscode import show

    model = SG9Servo()
    show(model, names=["sg9_servo"])
