"""Design parameters that are *not* servo-derived.

Companion to :mod:`pantilt_build123d.servo_spec`. Like that module this one is
deliberately **dependency-free** so FreeCAD's own Python can import it.

The split matters. Three kinds of dimension appear in this design, and the
original model held all three as bare literals side by side, which is why it did
not survive a servo size change:

  servo-derived   scales with the servo          -> servo_spec.ServoSpec
  fastener/stock  fixed by purchased hardware    -> here (M2, 3 mm rod)
  process         fixed by the printer/assembly  -> here (walls, clearances)
  structural      a design choice, payload-driven-> here (DesignParams)

An M2 screw does not get bigger because the servo did. Neither does a 0.4 mm
nozzle's minimum sane wall. Anything in this module that *does* need to grow
with the servo is expressed as ``max(floor, servo-derived requirement)`` so the
SG90 baseline is preserved exactly while larger servos scale up.
"""

from dataclasses import dataclass


# ---------------------------------------------------------------------------
# Process — set by the printer and assembly method
# ---------------------------------------------------------------------------

WALL_T = 2.5
"""Structural wall thickness. Several perimeters at a 0.4 mm nozzle."""

PLATE_T = 2.5
"""Thickness of the host plate and each swivel-bearing disc."""

FIT_CLEARANCE = 0.2
"""Radial clearance for a part that must rotate or slide against another."""

POCKET_CLEARANCE = 0.2
"""Radial clearance in a horn pocket."""

POCKET_EXTRA_DEPTH = 0.2
"""Extra pocket depth beyond the nominal horn thickness."""

BORE_CLEARANCE = 0.2
"""Radial clearance on a pivot bore running on a smooth shaft."""

BOOLEAN_OVERSHOOT = 0.1
"""Small overshoot on cutting tools so coplanar faces do not confuse OCCT."""


# ---------------------------------------------------------------------------
# Pan thrust bearing: concentric relief grooves
# ---------------------------------------------------------------------------
#
# The pan bearing is a flat thrust face -- pan_static_bearing's top rubs on
# upper_pan_bracket's disc underside through the whole 360 deg sweep. Two smooth
# printed faces in full contact tend to wring together, so breakaway friction is
# high and inconsistent, and any debris has to be ploughed rather than escaping.
#
# Cutting concentric grooves into ONE of the two faces leaves narrow annular
# lands. Grooving *both* faces would let them nest and interlock, so only the
# static disc is grooved; the rotating face stays flat.
#
# Be honest about the mechanism: ideal Coulomb friction is area-independent, so
# this does not scale friction down with contact area. What it does reduce is the
# adhesive component and the wringing, which is what dominates *static* friction
# between two smooth polymer faces -- and static friction is what a small servo
# has to overcome to start moving. It also gives wear debris somewhere to go.

BEARING_GROOVE_DEPTH = 0.6
"""Groove depth. ~3 layers at 0.2 mm; deeper only weakens a 2.5 mm disc."""

BEARING_LAND_WIDTH = 1.6
"""Width of each contact land. Keep >= 3 extrusion widths so lands print solid.

Land width here is limited by *printability*, not by contact pressure. A ~200 g
tilted assembly over the ~1330 mm2 of remaining land is about 0.0015 MPa against
PLA's ~50 MPa yield -- five orders of magnitude of margin, so creep and
embossing are not a concern at this scale.

Defaults give ~32% less rubbing area. Narrowing to 1.2 with a 2.4 mm groove
takes it to ~50%; both are safe, so tune for feel.
"""

BEARING_GROOVE_WIDTH = 1.6
"""Width of each relief groove."""


# ---------------------------------------------------------------------------
# Fasteners and stock — set by what you buy
# ---------------------------------------------------------------------------

M2_CLEARANCE_R = 1.1
"""Clearance hole radius for an M2 screw."""

M2_THREAD_R = 1.0
"""Thread-forming hole radius for an M2 screw into printed plastic."""

M2_SCREW_LEN = 8.0
"""Length of the M2 screw retaining the tilt servo's ear tab."""

COUNTER_ROD_D = 3.0
"""Diameter of the smooth steel counter-shaft rod.

Only used when the tilt servo does **not** provide its own rear shaft; see
``ServoSpec.has_rear_shaft``.
"""

COUNTER_ROD_ENGAGE = 6.0
"""Total bore depth engaging the pressed-in counter-shaft rod."""

MIN_PIVOT_ENGAGEMENT_RATIO = 0.5
"""Minimum pivot engagement as a fraction of shaft diameter.

Applies when the tilt servo supplies its own rear shaft. The counter plate need
not be engaged over its full thickness -- a partial engagement is a perfectly
good journal -- but much under half a diameter starts to rock.
"""


# ---------------------------------------------------------------------------
# Structural design choices
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class DesignParams:
    """Choices that are the designer's, not the servo's or the printer's."""

    yoke_length: float = 40.0
    """Payload-driven. How far the tilt yoke reaches back in -X.

    This is deliberately *not* servo-derived: it is set by what you bolt to the
    yoke, not by how big the tilt servo is. Validated for clearance rather than
    computed.
    """

    yoke_height_min: float = 10.0
    """Floor for the tilt plate height; grows if the horn arm demands it."""

    buildup_width_min: float = 14.0
    """Floor for the horn-buildup block width; grows with the horn hub."""

    shaft_end_margin: float = 1.0
    """Material kept beyond the horn hub at the yoke's +X end."""

    bearing_bore_clearance: float = 1.0
    """Extra radius on the static bearing's inner bore, past the servo body."""

    gear_cover_lead_in: bool = True
    """Taper the top of the gear-cover clearance bore at 45 deg.

    The bore is cut up from the part's underside and originally ended in a flat
    ceiling -- the largest support-requiring overhang in the whole part set. A
    45 deg taper is self-supporting, so the support disappears.

    The taper height is derived, not fixed: it runs from the bore radius in to
    the horn pocket radius, so the cone blends into the pocket already above it
    instead of leaving a fresh flat ledge. It is clamped to the material
    actually available above the bore.

    Set False for the pre-taper geometry.
    """

    bearing_grooves: bool = True
    """Cut concentric relief grooves into the pan thrust bearing's static face.

    Set False to get the original full-face contact (and the pre-groove
    baseline geometry).
    """

    plate_size: float = None  # type: ignore[assignment]
    """Host plate / bearing disc across-flats size.

    ``None`` means "derive from the servo's bounding-box diagonal", which is what
    the original model did. Note that derivation includes the cosmetic cable
    stub, so a decorative change moves a structural dimension -- set this
    explicitly to break that coupling (see docs/freecad-conversion-plan.md).
    """

    def yoke_height(self, horn) -> float:
        """Tilt plate height: the floor, or enough to house the horn arm."""
        needed = horn.arm_width + 2 * WALL_T + 2 * POCKET_CLEARANCE
        return max(self.yoke_height_min, needed)

    def buildup_width(self, horn) -> float:
        """Buildup block width: the floor, or enough to wrap the horn hub."""
        needed = 2 * (horn.hub_outer_radius + POCKET_CLEARANCE + WALL_T)
        return max(self.buildup_width_min, needed)

    def resolve_plate_size(self, pan_spec) -> float:
        return self.plate_size if self.plate_size is not None else pan_spec.bbox_diagonal


DEFAULTS = DesignParams()
