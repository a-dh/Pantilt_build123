#!/usr/bin/env python
"""Arrange the printed pan-tilt parts on a Flashforge Creator Pro 2 bed.

Unlike ``export_parts.py``, which writes each part in *design orientation* and
leaves placement to you, this script bakes in a deliberate print orientation per
part and lays the parts out on the bed, then writes a single combined plate you
can drop straight into the slicer.

Usage:
    python arrange_for_print.py [output_dir]     # default: ./export/plate

Orientation policy
------------------
Three things drive every choice below, in order:

1. **Friction surfaces face the glass.** The pan bearing is a flat thrust
   bearing: ``pan_static_bearing``'s top face rubs on ``upper_pan_bracket``'s
   disc underside through the full 360 deg sweep. A face printed against the
   build plate is far smoother than the same face printed as a top surface, so
   *both halves of that rubbing pair are oriented plate-down*. This is the single
   biggest print-side lever on pan friction.

2. **Round holes want a vertical axis.** A bore printed with its axis along Z
   comes out round. A horizontal bore is bridged at the top and prints slightly
   oval, tight, and rough. Where a bore has to be horizontal it is called out
   below as a ream-after-printing operation.

3. **Layers perpendicular to the load path.** FDM parts split between layers.
   Orient so the principal load does not try to peel one layer off the next.

Where those goals conflict the earlier one wins, and the compromise is stated in
the part's note so it is a visible decision rather than an accident.
"""

from pathlib import Path
import sys

from build123d import Axis, Mesher, Pos, Unit, export_step, export_stl

from pantilt_build123d.pan_tilt_assembly import build_assembly

# --- Flashforge Creator Pro 2 -------------------------------------------------
# Adjust if your machine differs; everything downstream is derived.
BED_X = 200.0
BED_Y = 148.0
BED_Z = 150.0

EDGE_MARGIN = 6.0   # keep parts off the bed edge (clips, priming, skirt)
PART_GAP = 6.0      # between parts: room for skirts and for a spatula

# IDEX: with both extruders active the second nozzle parks and eats usable X.
# Set to 0.0 if you are printing single-material with the left head only.
IDEX_X_PENALTY = 18.0

# Mesh fidelity, matched to export_parts.py so the two agree.
LINEAR_DEFLECTION = 0.01
ANGULAR_DEFLECTION = 0.05


# name -> (rotations applied in order, note)
# Rotations are (Axis, degrees) applied about the world axes.
ORIENTATIONS = {
    "host_plate": (
        [],
        "Flat, as designed. 2.5 mm slab, largest face down, no supports. "
        "Neither face is a rubbing surface, so orientation is free.",
    ),
    "pan_static_bearing": (
        [(Axis.X, 180)],
        "FLIPPED. Its +Z face is the stationary half of the pan thrust bearing; "
        "flipping puts that face on the glass for the smoothest finish. The "
        "face that ends up on top only meets the static host plate.",
    ),
    "upper_pan_bracket": (
        [],
        "As designed. The disc underside is the rotating half of the thrust "
        "bearing and is already plate-down. Bracket rises ~31 mm and is "
        "self-supporting. COMPROMISE: the counter-shaft boss bore is horizontal "
        "-- ream to 3 mm after printing, or use a rear-shaft tilt servo, which "
        "removes the boss entirely.",
    ),
    "tilt_yoke": (
        [],
        "Flat, as designed -- 10 mm tall and stable. The horn pocket lands on a "
        "vertical face and needs no support. COMPROMISE: the pivot bore is "
        "horizontal; ream to size after printing.",
    ),
}

PRINTED_PARTS = tuple(ORIENTATIONS)


def _axis_name(axis):
    # Axis.X returns a fresh instance on each access, so compare directions.
    d = axis.direction
    for label, unit in (("X", (1, 0, 0)), ("Y", (0, 1, 0)), ("Z", (0, 0, 1))):
        if abs(d.X - unit[0]) < 1e-9 and abs(d.Y - unit[1]) < 1e-9 and abs(d.Z - unit[2]) < 1e-9:
            return label
    return "?"


def orient(part, rotations):
    """Apply the print rotations, then drop the part onto Z=0 at the origin."""
    for axis, degrees in rotations:
        part = part.rotate(axis, degrees)
    bb = part.bounding_box()
    return Pos(-bb.min.X, -bb.min.Y, -bb.min.Z) * part


def shelf_pack(items, width, height):
    """Lay out (name, dx, dy) on shelves. Returns placements and the extent used.

    Deliberately simple: sort by depth, fill a row until it runs out of width,
    then start a new row. For four parts this is optimal in practice and stays
    readable, which matters more here than packing density.
    """
    ordered = sorted(items, key=lambda i: -i[2])
    placements = {}
    cursor_x = cursor_y = 0.0
    shelf_depth = 0.0
    used_x = 0.0

    for name, dx, dy in ordered:
        if cursor_x > 0 and cursor_x + dx > width:
            cursor_y += shelf_depth + PART_GAP
            cursor_x = 0.0
            shelf_depth = 0.0
        if cursor_y + dy > height:
            raise ValueError(
                f"{name} does not fit: needs {dy:.1f} mm of depth at "
                f"y={cursor_y:.1f}, but only {height:.1f} mm is usable"
            )
        placements[name] = (cursor_x, cursor_y)
        cursor_x += dx + PART_GAP
        used_x = max(used_x, cursor_x - PART_GAP)
        shelf_depth = max(shelf_depth, dy)

    return placements, used_x, cursor_y + shelf_depth


def main(out_dir="export/plate", idex=True):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    parts = build_assembly()["parts"]
    missing = [n for n in PRINTED_PARTS if n not in parts]
    if missing:
        raise KeyError(f"build_assembly() is missing printed parts: {missing}")

    usable_x = BED_X - 2 * EDGE_MARGIN - (IDEX_X_PENALTY if idex else 0.0)
    usable_y = BED_Y - 2 * EDGE_MARGIN

    oriented = {}
    footprints = []
    for name in PRINTED_PARTS:
        rotations, _ = ORIENTATIONS[name]
        p = orient(parts[name], rotations)
        bb = p.bounding_box()
        if bb.size.Z > BED_Z:
            raise ValueError(f"{name} is {bb.size.Z:.1f} mm tall; bed height is {BED_Z}")
        oriented[name] = p
        footprints.append((name, bb.size.X, bb.size.Y))

    placements, used_x, used_y = shelf_pack(footprints, usable_x, usable_y)

    # Centre the packed block on the bed.
    offset_x = EDGE_MARGIN + (usable_x - used_x) / 2
    offset_y = EDGE_MARGIN + (usable_y - used_y) / 2

    placed = []
    print(f"Flashforge Creator Pro 2 -- bed {BED_X:.0f} x {BED_Y:.0f} x {BED_Z:.0f} mm")
    print(f"usable {usable_x:.0f} x {usable_y:.0f} mm"
          f"{'  (IDEX X penalty applied)' if idex else '  (single-extruder)'}\n")

    for name in PRINTED_PARTS:
        px, py = placements[name]
        p = Pos(offset_x + px, offset_y + py, 0) * oriented[name]
        placed.append(p)
        bb = p.bounding_box()
        rotations, note = ORIENTATIONS[name]
        rot = ", ".join(f"{_axis_name(a)}{d:+g}°" for a, d in rotations) or "as designed"
        print(f"  {name}")
        print(f"    orientation  {rot}")
        print(f"    footprint    {bb.size.X:6.2f} x {bb.size.Y:6.2f} mm,"
              f" {bb.size.Z:5.2f} mm tall")
        print(f"    at           x={bb.min.X:6.2f}  y={bb.min.Y:6.2f}")
        print(f"    why          {note}\n")

        export_step(p, str(out / f"{name}.step"), unit=Unit.MM)

    # Combined plate: one file, everything in bed coordinates.
    mesher = Mesher(unit=Unit.MM)
    for p in placed:
        mesher.add_shape(
            p,
            linear_deflection=LINEAR_DEFLECTION,
            angular_deflection=ANGULAR_DEFLECTION,
        )
    mesher.write(str(out / "plate.3mf"))

    from build123d import Compound

    export_stl(
        Compound(children=placed),
        str(out / "plate.stl"),
        tolerance=LINEAR_DEFLECTION,
        angular_tolerance=ANGULAR_DEFLECTION,
    )

    print(f"packed footprint {used_x:.1f} x {used_y:.1f} mm "
          f"({100 * used_x / usable_x:.0f}% x {100 * used_y / usable_y:.0f}% of usable bed)")
    print(f"\nwrote {out.resolve()}/")
    print("  plate.3mf   all four parts, positioned -- load this in FlashPrint/Orca")
    print("  plate.stl   same, universal fallback")
    print("  <part>.step per-part, oriented and positioned, B-rep")
    print("\nSlicer notes for the FFCP2:")
    print("  - Ream the horizontal Ø3 bores after printing (yoke pivot, boss).")
    print("  - Set first-layer horizontal expansion / elephant-foot compensation:")
    print("    a squished first layer raises a lip on the bearing faces.")
    print("  - Iron the top face of upper_pan_bracket's disc only if you invert")
    print("    the policy above and print that face upward.")
    print("  - Enclosed chamber suits ABS/ASA; watch heat creep with PLA.")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "export/plate")
