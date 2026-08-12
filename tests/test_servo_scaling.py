"""Regression tests for building the assembly at several servo sizes.

The SG90 baseline values are the as-built geometry measured before the model was
parameterised; they must not move. The scaling tests cover what used to break
silently: mixed servo sizes across the two axes, and the counter-shaft variant.
"""

import pytest
from build123d import Align, Cylinder, Location

from conftest import intersect_volume, solid_volume

from pantilt_build123d.pan_tilt_assembly import build_assembly
from pantilt_build123d.servo_spec import (
    MG996R,
    SG90,
    ST3215,
    STS3032,
    STS3032_C036,
)

# Measured from the model before parameterisation. These are the contract.
SG90_VOLUMES = {
    "pan_servo": 7232.772,
    "tilt_servo": 7047.055,
    "host_plate": 6422.500,
    "pan_static_bearing": 4865.978,
    "upper_pan_bracket": 12943.205,
    "pan_horn": 431.447,
    "counter_shaft_rod": 81.996,
    "tilt_horn": 431.447,
    "tilt_yoke": 5490.387,
}

SG90_JOINTS = {"pan": (5.0, 0.0, 21.5), "tilt": (20.2, -21.5, 30.0)}


@pytest.fixture(scope="module")
def baseline():
    return build_assembly()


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
        (MG996R, SG90),  # big pan carrying a small tilt -- serves priority 1
        (SG90, MG996R),
    ],
    ids=lambda s: s.name,
)
def test_builds_at_mixed_sizes(pan, tilt):
    parts = build_assembly(pan_spec=pan, tilt_spec=tilt)["parts"]
    for name, part in parts.items():
        assert solid_volume(part) > 0, f"{name} came out empty"


@pytest.mark.parametrize("pan,tilt", [(MG996R, SG90), (SG90, MG996R)], ids=lambda s: s.name)
def test_tilt_horn_concentric_with_its_own_servo(pan, tilt):
    """The tilt horn must sit on the *tilt* servo's gear cover.

    Regression: this geometry was previously derived from the pan servo, so a
    mixed-size build placed the horn several mm off the shaft with no error.
    """
    parts = build_assembly(pan_spec=pan, tilt_spec=tilt)["parts"]
    hub_base_y = parts["tilt_horn"].bounding_box().max.Y
    assert hub_base_y == pytest.approx(-tilt.gear_cover_top_z, abs=1e-6)


@pytest.mark.parametrize("pan,tilt", [(SG90, SG90), (MG996R, MG996R), (MG996R, SG90)], ids=lambda s: s.name)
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


@pytest.mark.parametrize("tilt", [STS3032_C036, ST3215], ids=lambda s: s.name)
def test_rear_shaft_servo_drops_the_printed_counter_shaft(tilt):
    """A servo with its own rear output makes the rod and boss unnecessary."""
    parts = build_assembly(pan_spec=SG90, tilt_spec=tilt)["parts"]
    assert "counter_shaft_rod" not in parts
    assert solid_volume(parts["tilt_yoke"]) > 0


def test_rear_shaft_removes_printed_material():
    """The boss is real printed material; dropping it should show up."""
    with_boss = build_assembly(pan_spec=SG90, tilt_spec=STS3032)["parts"]
    without = build_assembly(pan_spec=SG90, tilt_spec=STS3032_C036)["parts"]
    assert solid_volume(without["upper_pan_bracket"]) < solid_volume(
        with_boss["upper_pan_bracket"]
    )


def test_bad_horn_shaft_pairing_is_rejected():
    from dataclasses import replace

    from pantilt_build123d.servo_spec import HornSpec

    bad = replace(MG996R, horn=HornSpec())  # SG90 horn on an MG996R shaft
    with pytest.raises(ValueError, match="cannot receive shaft"):
        build_assembly(pan_spec=bad)
