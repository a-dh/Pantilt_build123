"""Shared geometry helpers for the tests.

Two build123d behaviours make the obvious measurements unreliable on the ``Part``
subclasses in this package (``SG9Servo``, ``SG9ServoHorn``,
``SG9ServoHornPocket``), which pass a ``.wrapped`` shape to ``Part.__init__``:

1. ``part.volume`` reports **0** even when the wrapped shape is a valid solid
   with real volume. Sum the solids instead.

2. ``a & b`` with a subclass on the left returns a ``Sketch`` wrapping an empty
   compound rather than the intersection solid. Intersect solid-by-solid
   instead.

Both bite silently -- they produce 0, not an error -- so a test written the
obvious way passes vacuously. The model itself is unaffected: its booleans all
have plain shapes on the left.
"""


def solid_volume(shape):
    """Total volume of a shape's solids; 0.0 for None or a solid-less shape."""
    if shape is None:
        return 0.0
    solids = shape.solids()
    return sum(s.volume for s in solids) if solids else 0.0


def intersect_volume(a, b):
    """Volume common to ``a`` and ``b``, computed solid-by-solid."""
    total = 0.0
    for sa in a.solids():
        for sb in b.solids():
            total += solid_volume(sa.intersect(sb))
    return total


def subtract_volume(a, b):
    """Volume of ``a`` with ``b`` removed, computed solid-by-solid."""
    total = 0.0
    for sa in a.solids():
        remainder = sa
        for sb in b.solids():
            if remainder is None:
                break
            remainder = remainder.cut(sb)
        total += solid_volume(remainder)
    return total
