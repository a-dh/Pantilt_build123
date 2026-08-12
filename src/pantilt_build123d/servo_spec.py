"""Servo and horn geometry specifications.

This module is deliberately **dependency-free** — plain dataclasses and
arithmetic, no ``build123d`` import. Two consumers rely on that:

  - the build123d model, which is the master
  - the FreeCAD generator, which runs under FreeCAD's own Python 3.12 and
    cannot import build123d (see docs/freecad-conversion-plan.md)

Keeping the numbers here, and only here, is what stops the two models drifting.

Three kinds of dimension
------------------------
The design mixes dimensions that scale with the servo and dimensions that do
not. Conflating them is why the model did not previously survive a size change:

  servo-derived   body, covers, shaft, ears, horn   -> this module
  fastener/stock  M2 screws, 3 mm rod, screw depth  -> params.py
  process         wall thickness, print clearances  -> params.py

Only the first kind belongs in a ``ServoSpec``.

Provenance
----------
Every spec carries a ``provenance`` string. ``SG90`` is the verified baseline —
it reproduces the as-built model exactly. The others are marked with how well
their numbers are known, because a wrong body dimension yields a part that does
not fit. **Confirm against the datasheet before you cut plastic.**
"""

from dataclasses import dataclass, field, replace
from typing import Optional, Tuple


@dataclass(frozen=True)
class HornSpec:
    """Single-arm servo horn geometry.

    The horn is not cosmetic: ``SG9ServoHornPocket`` derives clearance pockets
    from it, and those pockets are cut into two *printed* parts
    (``upper_pan_bracket`` and ``tilt_yoke``). A horn that does not match the
    servo produces parts that do not assemble.
    """

    hub_outer_radius: float = 4.0
    hub_inner_radius: float = 2.5        # spline bore; must clear shaft_diameter/2
    shaft_engage_depth: float = 5.0      # = shaft protrusion above the gear cover
    hub_height: float = 7.5              # shaft_engage_depth + cup_depth
    arm_length: float = 17.0
    arm_width: float = 4.0
    arm_thickness: float = 2.5           # also cup_depth, for a flush top
    arm_hole_positions: Tuple[float, ...] = (5.0, 10.0, 15.0)
    arm_hole_radius: float = 1.0
    center_screw_radius: float = 1.0     # retaining screw shaft bore
    cup_depth: float = 2.5               # counterbore for the screw head
    screw_head_radius: float = 2.0

    def fits_shaft(self, shaft_diameter: float) -> bool:
        """True if the spline bore can actually receive this shaft."""
        return self.hub_inner_radius >= shaft_diameter / 2


@dataclass(frozen=True)
class ServoSpec:
    """Everything the assembly needs to know about one servo.

    Body origin is the body centre; the shaft is offset in +X by
    ``shaft_center_x``. Ears sit at ``ear_height_pos`` measured up from the
    body bottom.
    """

    name: str

    # --- body ---
    body_length: float
    body_width: float
    body_height: float

    # --- gear covers ---
    cover_length: float
    cover_height: float

    # --- output shaft ---
    shaft_diameter: float
    shaft_height: float
    spline_teeth: int = 25
    spline_depth: float = 0.4

    # --- side mounting ears ---
    ear_thickness: float = 2.0
    ear_height_pos: float = 17.0
    ear_hole_dia: float = 2.0
    ear_hole_offset: float = 4.0

    # --- cable stub (visualisation only) ---
    cable_pitch: float = 1.27
    cable_conductor_dia: float = 1.2
    cable_stub_length: float = 10.0

    # --- matching horn ---
    horn: HornSpec = field(default_factory=HornSpec)

    # --- capabilities the assembly branches on ---
    # Serial-bus servos are often sold in a double-shaft variant with a second
    # output collinear with the first. Where that exists, the printed
    # counter-shaft boss, its bore and the 3 mm rod are all unnecessary.
    has_rear_shaft: bool = False
    rear_shaft_diameter: Optional[float] = None
    rear_shaft_length: float = 4.0
    """Protrusion of the rear shaft beyond the body's -Z face."""

    provenance: str = "unverified"

    # ---- derived geometry (closed form; no face queries) ----

    @property
    def shaft_center_x(self) -> float:
        """X offset of the output shaft from the body centre."""
        return self.body_length / 2 - self.cover_length / 2

    @property
    def shaft_top_z(self) -> float:
        """Z of the shaft tip, i.e. where a horn's hub base sits... plus cover."""
        return self.body_height / 2 + self.shaft_height

    @property
    def gear_cover_top_z(self) -> float:
        """Z of the top face of the final gear cover."""
        return self.body_height / 2 + self.cover_height

    @property
    def gear_cover_clearance_radius(self) -> float:
        """Radius swept by the gear covers about the shaft axis."""
        return 3 * self.body_width / 4

    @property
    def ear_length(self) -> float:
        return 2 * self.ear_hole_offset

    @property
    def ear_center_z(self) -> float:
        """Z of the ear tab centre, relative to the body centre."""
        return -self.body_height / 2 + self.ear_height_pos

    @property
    def ear_top_z(self) -> float:
        return self.ear_center_z + self.ear_thickness / 2

    @property
    def bbox_diagonal(self) -> float:
        """Diagonal of the servo's own bounding box.

        Retained because the original model sized the host plate from it. Note
        this includes the *cable stub*, so a cosmetic change moves it — prefer
        an explicit plate size (see params.PLATE_SIZE).
        """
        x = (self.body_length / 2 + self.ear_length) + (
            self.body_length / 2 + self.cable_stub_length
        )
        y = self.body_width
        z = (self.body_height / 2 + self.shaft_height) + self.body_height / 2
        return (x * x + y * y + z * z) ** 0.5

    def validate(self) -> list:
        """Return a list of human-readable geometry problems; empty if sane."""
        problems = []
        if not self.horn.fits_shaft(self.shaft_diameter):
            problems.append(
                f"{self.name}: horn spline bore r={self.horn.hub_inner_radius} "
                f"cannot receive shaft r={self.shaft_diameter / 2}"
            )
        if self.horn.shaft_engage_depth > self.shaft_height:
            problems.append(
                f"{self.name}: horn engages {self.horn.shaft_engage_depth} mm "
                f"but the shaft is only {self.shaft_height} mm tall"
            )
        if self.ear_height_pos > self.body_height:
            problems.append(
                f"{self.name}: ear at {self.ear_height_pos} mm is above the "
                f"{self.body_height} mm body"
            )
        if self.has_rear_shaft and self.rear_shaft_diameter is None:
            problems.append(f"{self.name}: has_rear_shaft set but no diameter given")
        return problems


# ---------------------------------------------------------------------------
# Catalogue
# ---------------------------------------------------------------------------

#: The verified baseline. These are exactly the values the original
#: ``SG9Servo``/``SG9ServoHorn`` defaults encoded, so building with this spec
#: reproduces the as-built geometry bit-for-bit.
SG90 = ServoSpec(
    name="SG90",
    body_length=22.0,
    body_width=12.0,
    body_height=23.0,
    cover_length=12.0,
    cover_height=5.0,
    shaft_diameter=5.0,
    shaft_height=10.0,
    spline_teeth=25,
    spline_depth=0.4,
    ear_thickness=2.0,
    ear_height_pos=17.0,
    ear_hole_dia=2.0,
    ear_hole_offset=4.0,
    horn=HornSpec(),
    provenance="verified — reproduces the as-built model exactly",
)

#: Metal-gear sibling of the SG90 in the same envelope.
MG90S = replace(
    SG90,
    name="MG90S",
    body_length=22.8,
    body_width=12.2,
    body_height=22.5,
    provenance="body from published specs; covers/ears assumed same as SG90 — CONFIRM",
)

#: Standard-size hobby servo. Body dimensions are widely published and
#: consistent; the cover and ear geometry below are proportional estimates.
MG996R = ServoSpec(
    name="MG996R",
    body_length=40.7,
    body_width=19.7,
    body_height=42.9,
    cover_length=20.0,
    cover_height=8.0,
    shaft_diameter=5.8,          # 25T spline
    shaft_height=10.0,
    spline_teeth=25,
    ear_thickness=2.5,
    ear_height_pos=32.0,
    ear_hole_dia=3.0,            # M3, not M2
    ear_hole_offset=5.0,
    horn=HornSpec(
        hub_outer_radius=5.5,
        hub_inner_radius=2.9,    # must clear the 5.8 mm shaft
        shaft_engage_depth=5.0,
        hub_height=8.0,
        arm_length=21.0,
        arm_width=5.5,
        arm_thickness=3.0,
        arm_hole_positions=(7.0, 12.0, 17.0),
        cup_depth=3.0,
        screw_head_radius=2.5,
    ),
    provenance="body 40.7x19.7x42.9 published; covers/ears/horn ESTIMATED — CONFIRM",
)

#: Feetech ultra-compact serial bus servo — very nearly an SG90 envelope,
#: which makes it the natural bus-servo entry point for this design.
#: The -C036 variant is double-shaft; set ``has_rear_shaft`` for that part number.
STS3032 = ServoSpec(
    name="Feetech STS3032",
    body_length=23.0,
    body_width=12.0,
    body_height=27.5,
    cover_length=12.0,
    cover_height=5.0,
    shaft_diameter=5.0,
    shaft_height=10.0,
    ear_thickness=2.0,
    ear_height_pos=17.0,
    ear_hole_dia=2.0,
    ear_hole_offset=4.0,
    horn=HornSpec(),
    has_rear_shaft=False,
    provenance="body 23x12x27.5 published; mounting/horn ESTIMATED from SG90 — CONFIRM",
)

#: The double-shaft part number. Its rear output makes the printed
#: counter-shaft boss, bore and 3 mm rod redundant.
STS3032_C036 = replace(
    STS3032,
    name="Feetech STS3032-C036 (double shaft)",
    has_rear_shaft=True,
    rear_shaft_diameter=5.0,
    provenance="double-shaft variant confirmed by vendor; rear shaft dia ESTIMATED — CONFIRM",
)

#: Waveshare ST3215 — a rebadged Feetech STS3215. Standard-size bus servo, and
#: itself a **dual-axis (double-shaft)** part: multiple vendors describe the
#: STS3215 as "double shaft ... 45.2 x 24.7 x 35 mm", and it is the servo the
#: SO-ARM100 open-source arm is built from. Its rear output removes the need for
#: the printed counter-shaft boss entirely.
#:
#: Note the trade-off against CLAUDE.md priority 1: at 24.7 mm wide and 35 mm
#: tall this roughly doubles the tilt stack-up versus an SG90-class servo. Good
#: choice for the pan axis; heavy for tilt unless the payload demands the torque.
ST3215 = ServoSpec(
    name="Waveshare ST3215 / Feetech STS3215",
    body_length=45.2,
    body_width=24.7,
    body_height=35.0,
    cover_length=22.0,
    cover_height=8.0,
    shaft_diameter=6.0,
    shaft_height=10.0,
    ear_thickness=3.0,
    ear_height_pos=25.0,
    ear_hole_dia=3.0,
    ear_hole_offset=5.0,
    horn=HornSpec(
        hub_outer_radius=6.0,
        hub_inner_radius=3.0,
        hub_height=8.0,
        arm_length=22.0,
        arm_width=6.0,
        arm_thickness=3.0,
        arm_hole_positions=(8.0, 13.0, 18.0),
    ),
    has_rear_shaft=True,
    rear_shaft_diameter=6.0,
    provenance="body 45.2x24.7x35.0 and double-shaft confirmed across vendors; "
    "rear shaft dia and horn ESTIMATED — bus servos use a disc/flange horn, "
    "not the splined arm horn this design pockets for — CONFIRM before use",
)


# ---------------------------------------------------------------------------
# Counter-shaft survey — servos that supply their own tilt-axis counter-shaft
# ---------------------------------------------------------------------------
#
# CLAUDE.md requires the payload be borne on both sides of the tilt servo, with
# the counter-shaft collinear with the servo2 shaft "to prevent binding". Today
# that is a printed boss plus a pressed-in 3 mm rod, so collinearity depends on
# print accuracy. A servo with its own rear shaft makes it collinear *by
# construction* and deletes four features: `boss`, `rod_bore`, `rod2` and
# `rod_clearance_bore`.
#
#   Feetech STS3032-C036   23.0 x 12.0 x 27.5   4.5 kg.cm   double shaft
#       Best fit for the tilt axis. Same 12 mm width as the SG90 the yoke is
#       already built around, so the tilt-plate spacing is unchanged; only
#       +1 mm length and +4.5 mm height.
#
#   Feetech STS3215 / Waveshare ST3215
#                          45.2 x 24.7 x 35.0   19-30 kg.cm double shaft
#       Dual-axis as standard. Better suited to the pan axis; see the note on
#       ST3215 above for why it is expensive on the tilt stack-up.
#
#   Hiwonder LX-15D / LX-224 / HTD-45H
#       Built around off-the-shelf "dual-axis" U-brackets, so a rear idler is
#       part of the system and printed parts could be deleted outright.
#       Different bus protocol from Feetech — mixing ecosystems across the two
#       axes means two drivers.
#
#   Robotis Dynamixel XL330 + FPX330-H101
#       The idler is a separate accessory (hinge frames + idlers), not built
#       into the servo, so it does not remove parts — functionally the same
#       arrangement as the current printed boss and rod, just bought instead of
#       printed. Very small and light, which serves priority 1.
#
# NOT YET CONFIRMED for any of these: rear-shaft diameter, and whether the rear
# shaft is splined or a smooth idler. Both are needed to size
# `rod_clearance_bore`. Measure or datasheet before committing.


CATALOGUE = {
    s.name: s for s in (SG90, MG90S, MG996R, STS3032, STS3032_C036, ST3215)
}


def verified_specs():
    """Specs whose numbers are trustworthy enough to print from."""
    return [s for s in CATALOGUE.values() if s.provenance.startswith("verified")]


def counter_shaft_specs():
    """Specs that supply their own tilt-axis counter-shaft.

    Using one of these removes the printed boss, its bore, the 3 mm rod and the
    rod clearance bore, and makes counter-shaft collinearity mechanical rather
    than a function of print accuracy.
    """
    return [s for s in CATALOGUE.values() if s.has_rear_shaft]
