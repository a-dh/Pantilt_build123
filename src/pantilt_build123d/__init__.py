"""pantilt_build123d.

Pan-tilt geometry and modeling using build123d.

``SG9Servo`` is exposed lazily (PEP 562) rather than imported eagerly. That
keeps ``pantilt_build123d.servo_spec`` and ``pantilt_build123d.params``
importable without build123d present — which is what lets FreeCAD's own Python
read the design parameters directly. See docs/freecad-conversion-plan.md.
"""

__version__ = "0.1.0"

__all__ = ["SG9Servo"]


def __getattr__(name):
    if name == "SG9Servo":
        from pantilt_build123d.sg9_servo import SG9Servo

        return SG9Servo
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    return sorted(list(globals()) + __all__)
