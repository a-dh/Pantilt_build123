"""Regression tests for building the assembly at several servo sizes.

The SG90 baseline values are the as-built geometry measured before the model was
parameterised; they must not move. The scaling tests cover what used to break
silently: mixed servo sizes across the two axes, and the counter-shaft variant.
"""

import pytest
from build123d import Align, Cylinder, Location

from conftest import intersect_volume, solid_volume

from pantilt_build123d.pan_tilt_assembly import build_assembly
from pantilt_build123d.params import DesignParams
from pantilt_build123d.servo_spec import (
    MG996R,
    SG90,
    ST3215,
    STS3032,
    STS3032_C036,
)

# Measured from the model before parameterisation. These are the contract: the
# parameterisation itself must not move any of them.
#
# One number has since moved by deliberate design change rather than regression.
# The pan horn buildup used to be symmetric in Y "to contain the full
# double-ended arm", but the horn model is single-arm and so is the pocket cut
# from it, so the whole -Y half was solid material with nothing in it. Making it
# asymmetric and turning the arm to -X removed 1758.477 mm3 (-13.6%) of panned
# mass and cleared the sides the tilt yoke plates occupy.
#
#   upper_pan_bracket   12943.205  -> 11184.728   (pre-change value kept here)
SG90_VOLUMES = {
    "pan_servo": 7232.772,
    "tilt_servo": 7047.055,
    "host_plate": 6422.500,
    "pan_static_bearing": 4865.978,
    "upper_pan_bracket": 11184.728,
    "pan_horn": 431.447,
    "counter_shaft_rod": 81.996,
    "tilt_horn": 431.447,
    "tilt_yoke": 5490.387,
}

SG90_JOINTS = {"pan": (5.0, 0.0, 21.5), "tilt": (20.2, -21.5, 30.0)}


@pytest.fixture(scope="module")
def baseline():
    """The pre-groove geometry: the contract the parameterisation must preserve."""
    return build_assembly(
        design=DesignParams(bearing_grooves=False, gear_cover_lead_in=False)
    )


@pytest.mark.parametrize("name,expected", sorted(SG90_VOLUMES.items()))
def test_sg90_baseline_unchanged(baseline, name, expected):
    """Parameterising the model must not move the as-built SG90 geometry."""
    assert solid_volume(baseline["parts"][name]) == pytest.approx(expected, abs=1e-3)


def test_sg90_part_order_unchanged(baseline):
    assert list(baseline["parts"]) == list(SG90_VOLUMES)


@pytest.mark.parametrize("axis,expected", sorted(SG90_JOINTS.items()))
def test_sg90_joint_axes_unchanged(baseline, axis, expected):
    pos = baseline[f"{axis}_joint"].location.position
    assert (pos.X, pos.Y, pos.Z) == pytest.approx(expected, abs=1e-6)


@pytest.mark.parametrize(
    "pan,tilt",
    [
        (SG90, SG90),
        (MG996R, MG996R),
        (SG90, MG996R),  # small pan carrying a big tilt
    ],
    ids=lambda s: s.name,
)
def test_builds_at_mixed_sizes(pan, tilt):
    parts = build_assembly(pan_spec=pan, tilt_spec=tilt)["parts"]
    for name, part in parts.items():
        assert solid_volume(part) > 0, f"{name} came out empty"


@pytest.mark.parametrize("pan,tilt", [(SG90, MG996R), (MG996R, MG996R)], ids=lambda s: s.name)
def test_tilt_horn_concentric_with_its_own_servo(pan, tilt):
    """The tilt horn must sit on the *tilt* servo's gear cover.

    Regression: this geometry was previously derived from the pan servo, so a
    mixed-size build placed the horn several mm off the shaft with no error.
    """
    parts = build_assembly(pan_spec=pan, tilt_spec=tilt)["parts"]
    hub_base_y = parts["tilt_horn"].bounding_box().max.Y
    assert hub_base_y == pytest.approx(-tilt.gear_cover_top_z, abs=1e-6)


@pytest.mark.parametrize("pan,tilt", [(SG90, SG90), (MG996R, MG996R), (SG90, MG996R)], ids=lambda s: s.name)
def test_gear_cover_sweep_stays_clear(pan, tilt):
    """CLAUDE.md: the volume swept by the pan servo's gear covers must be empty.

    Checked over the Z band where the covers actually exist.
    """
    parts = build_assembly(pan_spec=pan, tilt_spec=tilt)["parts"]
    z0 = pan.body_height / 2
    sweep = Cylinder(
        radius=pan.gear_cover_clearance_radius + 0.2,
        height=pan.cover_height,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).move(Location((pan.shaft_center_x, 0, z0)))

    for name in ("upper_pan_bracket", "tilt_yoke"):
        assert intersect_volume(parts[name], sweep) == pytest.approx(0, abs=1e-6), (
            f"{name} intrudes into the gear-cover swept volume"
        )


# The catalogue rear_shaft_length values are unverified estimates and are
# currently SHORTER than the geometry requires (the shaft must cross the
# bracket wall before it reaches the counter plate). Tests that exercise a
# working counter-shaft therefore override it explicitly rather than pretending
# the catalogue value fits. See test_short_rear_shaft_is_rejected.
LONG_ENOUGH_SHAFT = 8.0


def _with_long_shaft(spec):
    from dataclasses import replace

    return replace(spec, rear_shaft_length=LONG_ENOUGH_SHAFT)


@pytest.mark.parametrize("tilt", [STS3032_C036, ST3215], ids=lambda s: s.name)
def test_rear_shaft_servo_drops_the_printed_counter_shaft(tilt):
    """A servo with its own rear output makes the rod and boss unnecessary."""
    parts = build_assembly(pan_spec=SG90, tilt_spec=_with_long_shaft(tilt))["parts"]
    assert "counter_shaft_rod" not in parts
    assert solid_volume(parts["tilt_yoke"]) > 0


@pytest.mark.parametrize("tilt", [STS3032_C036, ST3215], ids=lambda s: s.name)
def test_short_rear_shaft_is_rejected(tilt):
    """A shaft that cannot reach past the bracket wall must fail loudly.

    Regression: the rear-shaft branch originally placed the counter plate just
    outside the servo *body*, ignoring the bracket's +Y wall. That put the plate
    inside the wall (257 mm3 of interference) and left the shaft with no
    clearance bore to cross it.
    """
    with pytest.raises(ValueError, match="bracket wall"):
        build_assembly(pan_spec=SG90, tilt_spec=tilt)


def test_rear_shaft_removes_printed_material():
    """The boss is real printed material; dropping it should show up."""
    with_boss = build_assembly(pan_spec=SG90, tilt_spec=STS3032)["parts"]
    without = build_assembly(
        pan_spec=SG90, tilt_spec=_with_long_shaft(STS3032_C036)
    )["parts"]
    assert solid_volume(without["upper_pan_bracket"]) < solid_volume(
        with_boss["upper_pan_bracket"]
    )


# --- interference ------------------------------------------------------------

# A servo's shaft splines are modelled as teeth standing proud of the shaft,
# while the horn has a plain round bore -- so a correct spline fit registers as
# overlap. That is the model, not a defect.
ALLOWED_OVERLAPS = {
    frozenset({"pan_servo", "pan_horn"}),
    frozenset({"tilt_servo", "tilt_horn"}),
}


@pytest.mark.parametrize(
    "pan,tilt",
    [
        (SG90, SG90),
        (MG996R, MG996R),
        (SG90, MG996R),
        (SG90, _with_long_shaft(STS3032_C036)),
    ],
    ids=lambda s: s.name,
)
def test_no_part_interference(pan, tilt):
    """No two parts may occupy the same space at the as-built pose.

    Regression: the rear-shaft counter plate used to be built 2.3 mm inside the
    bracket wall, and nothing caught it -- the renders only looked wrong once
    someone viewed the assembly from the correct side.
    """
    parts = build_assembly(pan_spec=pan, tilt_spec=tilt)["parts"]
    names = list(parts)
    clashes = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if frozenset({a, b}) in ALLOWED_OVERLAPS:
                continue
            v = intersect_volume(parts[a], parts[b])
            if v > 1e-6:
                clashes.append(f"{a} n {b}: {v:.4f} mm3")
    assert not clashes, "parts interfere: " + "; ".join(clashes)


def test_bad_horn_shaft_pairing_is_rejected():
    from dataclasses import replace

    from pantilt_build123d.servo_spec import HornSpec

    bad = replace(MG996R, horn=HornSpec())  # SG90 horn on an MG996R shaft
    with pytest.raises(ValueError, match="cannot receive shaft"):
        build_assembly(pan_spec=bad)


# --- pan thrust bearing relief grooves ---------------------------------------


def _rubbing_face_area(part, z):
    from build123d import Axis

    return sum(
        f.area
        for f in part.faces().filter_by(Axis.Z)
        if abs(f.center().Z - z) < 1e-6
    )


RUBBING_FACE_Z = 11.5


def test_grooves_reduce_the_rubbing_area():
    plain = build_assembly(design=DesignParams(bearing_grooves=False))["parts"]
    grooved = build_assembly()["parts"]

    a_plain = _rubbing_face_area(plain["pan_static_bearing"], RUBBING_FACE_Z)
    a_grooved = _rubbing_face_area(grooved["pan_static_bearing"], RUBBING_FACE_Z)

    assert a_grooved < a_plain
    reduction = (a_plain - a_grooved) / a_plain
    assert 0.25 < reduction < 0.45, f"unexpected reduction {reduction:.1%}"


def test_grooves_do_not_touch_the_rotating_face():
    """Only the static disc is grooved; matching grooves would nest and bind."""
    plain = build_assembly(design=DesignParams(bearing_grooves=False))["parts"]
    grooved = build_assembly()["parts"]

    assert solid_volume(grooved["upper_pan_bracket"]) == pytest.approx(
        solid_volume(plain["upper_pan_bracket"]), abs=1e-6
    )


def test_outermost_land_reaches_the_rim():
    """The outer land carries the tilting moment at max radius (anti-wobble)."""
    grooved = build_assembly()["parts"]["pan_static_bearing"]
    plain = build_assembly(design=DesignParams(bearing_grooves=False))["parts"][
        "pan_static_bearing"
    ]
    assert grooved.bounding_box().size.X == pytest.approx(
        plain.bounding_box().size.X, abs=1e-6
    )


def test_grooves_survive_a_servo_size_change():
    parts = build_assembly(pan_spec=MG996R, tilt_spec=MG996R)["parts"]
    assert solid_volume(parts["pan_static_bearing"]) > 0


# --- gear-cover bore conical lead-in ------------------------------------------

# A downward face needs support when it is shallower than 45 deg from
# horizontal, i.e. normal.Z < -cos(45) = -0.707. Use -0.75 so a true 45 deg
# face counts as self-supporting.
NEEDS_SUPPORT_NZ = -0.75


def _support_area(part):
    """Area of downward faces too shallow to print unsupported."""
    z0 = part.bounding_box().min.Z
    total = 0.0
    for f in part.faces():
        try:
            n = f.normal_at(f.center())
        except Exception:
            continue
        if n.Z < NEEDS_SUPPORT_NZ and f.center().Z > z0 + 0.05:
            total += f.area
    return total


def test_lead_in_removes_the_flat_bore_ceiling():
    """The gear-cover bore ceiling was the largest support region in the set."""
    flat = build_assembly(design=DesignParams(gear_cover_lead_in=False))["parts"]
    tapered = build_assembly()["parts"]

    before = _support_area(flat["upper_pan_bracket"])
    after = _support_area(tapered["upper_pan_bracket"])

    assert after < before
    assert (before - after) / before > 0.5, "expected the bore ceiling to dominate"


def test_lead_in_face_is_self_supporting():
    """The replacement surface must be at 45 deg, not merely less flat."""
    import math

    part = build_assembly()["parts"]["upper_pan_bracket"]
    z0 = part.bounding_box().min.Z
    angles = []
    for f in part.faces():
        try:
            n = f.normal_at(f.center())
        except Exception:
            continue
        if -0.99 < n.Z < -0.05 and f.center().Z > z0 + 0.05 and f.area > 10:
            angles.append(math.degrees(math.asin(min(1.0, abs(n.Z)))))

    assert angles, "no sloped face found -- the lead-in did not get cut"
    assert all(a == pytest.approx(45.0, abs=0.5) for a in angles), angles


def test_lead_in_does_not_breach_the_buildup_top():
    """The 45 deg run is clamped to the material above the bore.

    Unclamped, a large servo's taper would punch out through the top of the
    buildup block.
    """
    for pan in (SG90, MG996R):
        # tilt matched to pan: a tall pan with a short tilt is rejected outright.
        tapered = build_assembly(pan_spec=pan, tilt_spec=pan)["parts"][
            "upper_pan_bracket"
        ]
        flat = build_assembly(
            pan_spec=pan,
            tilt_spec=pan,
            design=DesignParams(gear_cover_lead_in=False),
        )["parts"]["upper_pan_bracket"]
        assert tapered.bounding_box().max.Z == pytest.approx(
            flat.bounding_box().max.Z, abs=1e-6
        )
        assert solid_volume(tapered) > 0


def test_yoke_adapts_to_clear_the_pan_horn_block():
    """The yoke's -X reach is clipped only when it would foul the pan horn.

    Servos of similar height keep the full payload-driven yoke_length; the two
    only compete for space where they share a Z band.
    """
    for pan, tilt in ((SG90, SG90), (MG996R, MG996R), (SG90, MG996R)):
        asm = build_assembly(pan_spec=pan, tilt_spec=tilt)
        assert asm["yoke_length"] == pytest.approx(DesignParams().yoke_length)


def test_impossible_yoke_clearance_is_rejected():
    """A tall pan servo with a short tilt servo cannot be packed.

    The pan horn stack rises with the pan servo while the tilt axis stays low,
    so the yoke would have to clear the horn block and still hold the tilt horn
    pocket -- and there is not room for both. Regression: this used to produce
    silently interfering geometry.
    """
    with pytest.raises(ValueError, match="cannot both clear the pan horn block"):
        build_assembly(pan_spec=MG996R, tilt_spec=SG90)
