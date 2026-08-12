import pytest
from build123d.geometry import Axis

from conftest import intersect_volume, solid_volume, subtract_volume
from pantilt_build123d.servo_spec import MG996R, SG90
from pantilt_build123d.sg9_servo_horn import SG9ServoHorn, SG9ServoHornPocket


def assert_contains(horn, pocket):
    """Assert the pocket fully contains the horn without interference."""
    horn_v = solid_volume(horn)
    assert horn_v > 0, "test is meaningless if the horn has no volume"

    assert subtract_volume(horn, pocket) == pytest.approx(
        0, abs=1e-6
    ), "Horn is not fully contained in the pocket"

    assert intersect_volume(horn, pocket) == pytest.approx(horn_v, abs=1e-6)


def test_horn_pocket_contains_canonical_horn():
    horn = SG9ServoHorn()
    assert_contains(horn, SG9ServoHornPocket(horn, clearance=0.2))


def test_horn_pocket_contains_diagonal_horn():
    horn = SG9ServoHorn().rotate(Axis.Z, 45)
    assert_contains(horn, SG9ServoHornPocket(horn, clearance=0.2))


@pytest.mark.parametrize("spec", [SG90, MG996R], ids=lambda s: s.name)
def test_horn_pocket_tracks_servo_size(spec):
    """The pocket must follow the horn when the servo scales.

    These pockets are cut into printed parts, so a pocket that does not track
    the horn produces parts that will not assemble.
    """
    horn = SG9ServoHorn(spec=spec.horn)
    assert_contains(horn, SG9ServoHornPocket(horn, clearance=0.2))


@pytest.mark.parametrize("spec", [SG90, MG996R], ids=lambda s: s.name)
def test_horn_fits_its_own_servos_shaft(spec):
    """Each catalogue horn must actually receive its servo's shaft."""
    assert spec.horn.fits_shaft(spec.shaft_diameter), (
        f"{spec.name}: horn bore r={spec.horn.hub_inner_radius} cannot receive "
        f"shaft r={spec.shaft_diameter / 2}"
    )
