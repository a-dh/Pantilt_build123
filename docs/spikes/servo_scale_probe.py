# Spike: how far does the current design scale? See the "several servo sizes" audit.
# Run: venv/bin/python docs/spikes/servo_scale_probe.py
"""Build the assembly at two servo scales and check the CLAUDE.md invariants."""
import functools
from build123d import Cylinder, Align, Location
import pantilt_build123d.pan_tilt_assembly as A
from pantilt_build123d.sg9_servo import SG9Servo
from pantilt_build123d.sg9_servo_horn import SG9ServoHorn

SG90   = dict()
MG996R = dict(servo_length=40.7, servo_width=19.7, servo_height=42.9,
              cover_length=20.0, cover_height=8.0, shaft_diameter=5.8,
              ear_height_pos=32.0, ear_hole_offset=5.0)

def vol(shape):
    if shape is None: return 0.0
    sl = shape.solids()
    return sum(s.volume for s in sl) if sl else 0.0

def report(tag, kw):
    A.SG9Servo = functools.partial(SG9Servo, **kw)
    p = A.build_assembly()["parts"]
    s1 = SG9Servo(**kw)
    shaft_r = kw.get("shaft_diameter", 5) / 2
    print(f"\n===== {tag} =====")
    print(f"  servo {s1.length} x {s1.width} x {s1.body_height}   shaft dia {shaft_r*2}")

    # CLAUDE.md: gear-cover swept volume clear, in the Z band where the covers exist
    r  = s1.gear_cover_clearance_radius + 0.2
    z0 = s1.body_height / 2
    z1 = z0 + s1.gear_cover_height
    sweep = Cylinder(radius=r, height=z1 - z0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN))
    sweep = sweep.move(Location((s1.horn_mount.position.X, 0, z0)))
    for name in ("upper_pan_bracket", "tilt_yoke"):
        v = vol(p[name] & sweep)
        print(f"  [{'ok ' if v < 1e-6 else 'FAIL'}] {name:18} in gear-cover sweep (Z {z0:.1f}-{z1:.1f}): {v:9.3f} mm3")

    # horn must fit the shaft
    h = SG9ServoHorn()
    fits = 2.5 >= shaft_r
    print(f"  [{'ok ' if fits else 'FAIL'}] horn spline bore r=2.5 vs shaft r={shaft_r:.2f}")

    # yoke must span far enough in -Y to reach the tilt horn arm
    yb, hb = p["tilt_yoke"].bounding_box(), p["tilt_horn"].bounding_box()
    print(f"  [{'ok ' if yb.min.Y <= hb.min.Y + .01 else 'FAIL'}] yoke minY {yb.min.Y:7.2f} vs tilt_horn minY {hb.min.Y:7.2f}")

    # yoke (hardcoded 40 x 10) must still span the servo it wraps
    s2b = p["tilt_servo"].bounding_box()
    print(f"  [{'ok ' if yb.size.Z >= s2b.size.X else 'FAIL'}] yoke height {yb.size.Z:6.2f} vs servo2 width {s2b.size.X:6.2f}  (yoke Z is hardcoded 10)")

    # CLAUDE.md priority: tilt axis as low as possible above servo1 shaft top
    tilt_z = p["tilt_horn"].bounding_box().center().Z
    print(f"  tilt axis Z {tilt_z:6.2f}   servo1 shaft top Z {s1.horn_mount.position.Z:6.2f}"
          f"   -> stack-up {tilt_z - s1.horn_mount.position.Z:6.2f} mm")

report("BASELINE  SG90 (as designed)", SG90)
report("SCALED    MG996R-class", MG996R)
