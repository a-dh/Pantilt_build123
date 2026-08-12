# Spike: proves servo2 geometry is derived from servo1, so mixed sizes break silently.
# Run: venv/bin/python docs/spikes/servo_mixed_size_probe.py
"""servo2 is built with right_mount=False -- use that to give each axis a different size."""
from build123d import Color
import pantilt_build123d.pan_tilt_assembly as A
from pantilt_build123d.sg9_servo import SG9Servo

BIG = dict(servo_length=40.7, servo_width=19.7, servo_height=42.9,
           cover_length=20.0, cover_height=8.0, ear_height_pos=32.0)

def mixed_factory(**kw):
    # servo2 (tilt) is the only one built with right_mount=False
    if kw.get("right_mount") is False:
        return SG9Servo(**kw)              # tilt stays SG90
    return SG9Servo(**{**kw, **BIG})       # pan becomes MG996R-class

A.SG9Servo = mixed_factory
p = A.build_assembly()["parts"]

pan, tilt = SG9Servo(**BIG), SG9Servo(right_mount=False)
print(f"pan  servo: {pan.length} x {pan.width} x {pan.body_height}")
print(f"tilt servo: {tilt.length} x {tilt.width} x {tilt.body_height}\n")

s2b = p["tilt_servo"].bounding_box()
hb  = p["tilt_horn"].bounding_box()
yb  = p["tilt_yoke"].bounding_box()

# line 233 computes servo2's gear-cover face from servo1's dims
assumed = -(pan.body_height / 2 + pan.gear_cover_height)
actual  = s2b.min.Y
print(f"tilt horn placed at Y            = {assumed:8.2f}   (from servo1 dims, line 233)")
print(f"tilt servo's actual -Y face      = {actual:8.2f}")
print(f"  -> horn floats {assumed - actual:+.2f} mm from the shaft it is meant to grip\n")

# line 174 computes servo2's shaft axis from servo1's shaft offset
print(f"tilt axis Z placed at            = {hb.center().Z:8.2f}")
true_axis = s2b.min.Z + (tilt.length/2 - 6.0) + tilt.length/2
print(f"tilt servo's actual shaft axis Z = {true_axis:8.2f}")
print(f"  -> tilt axis off by {hb.center().Z - true_axis:+.2f} mm\n")

# does the yoke still enclose the servo it pivots on?
print(f"yoke Y span  {yb.min.Y:7.2f} .. {yb.max.Y:7.2f}")
print(f"servo2 Y span{s2b.min.Y:7.2f} .. {s2b.max.Y:7.2f}")
print(f"  -> yoke {'clears' if yb.min.Y <= s2b.min.Y and yb.max.Y >= s2b.max.Y else 'DOES NOT enclose'} the tilt servo")
