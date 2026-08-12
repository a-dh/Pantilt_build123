#!/usr/bin/env python
"""Render still views of the pan-tilt model to PNG (headless, via VTK).

Complements render_video.py, which animates the joints. This renders fixed
views chosen to show specific features -- the bearing relief grooves, the
conical bore lead-in, the counter-shaft variant, and the effect of a servo size
change -- at whatever angle actually shows them.

Run:  venv/bin/python render_stills.py [output_dir]     # default: ./docs/media
"""

import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

# render_video stubs out the OCP viewer on import, which is what we want here.
from render_video import _edge_polydata, _surface_polydata, edge_polylines

from pantilt_build123d.pan_tilt_assembly import build_assembly
from pantilt_build123d.params import DesignParams
from pantilt_build123d.servo_spec import (
    MG996R,
    SG90,
    STS3032_C036,
    counter_shaft_specs,
)
from pantilt_build123d.sg9_servo import SG9Servo

TESS_TOL = 0.15  # finer than the video: stills show the grooves close up
SIZE = (1400, 1050)


def scene_from(parts, offset=(0.0, 0.0, 0.0), only=None):
    """Tessellate a parts dict into renderable entries, optionally filtered."""
    off = np.array(offset, dtype=float)
    entries = []
    for name, part in parts.items():
        if only and name not in only:
            continue
        vlist, tris = part.tessellate(TESS_TOL)
        verts = np.array([(v.X, v.Y, v.Z) for v in vlist]) + off
        polylines = edge_polylines(part)
        everts = np.concatenate(polylines) + off if polylines else None
        entries.append(
            {
                "verts": verts,
                "faces": np.array(tris),
                "rgb": tuple(part.color)[:3],
                "everts": everts,
                "esizes": [len(p) for p in polylines],
            }
        )
    return entries


def render(entries, out_png, elev=22, azim=-60, zoom=0.52, alpha=1.0, bg=(1, 1, 1)):
    import vtk

    vtk.vtkMapper.SetResolveCoincidentTopologyToPolygonOffset()

    lo = np.min([e["verts"].min(axis=0) for e in entries], axis=0)
    hi = np.max([e["verts"].max(axis=0) for e in entries], axis=0)
    center = (lo + hi) / 2.0
    diag = float(np.linalg.norm(hi - lo))

    ren = vtk.vtkRenderer()
    ren.SetBackground(*bg)
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.AddRenderer(ren)
    rw.SetSize(*SIZE)
    if alpha >= 0.99:
        rw.SetMultiSamples(8)
    else:
        rw.SetMultiSamples(0)
        rw.SetAlphaBitPlanes(1)
        ren.SetUseDepthPeeling(1)
        ren.SetMaximumNumberOfPeels(12)
        ren.SetOcclusionRatio(0.0)

    for e in entries:
        sm = vtk.vtkPolyDataMapper()
        sm.SetInputData(_surface_polydata(e["verts"], e["faces"]))
        sa = vtk.vtkActor()
        sa.SetMapper(sm)
        prop = sa.GetProperty()
        prop.SetColor(*e["rgb"])
        prop.SetOpacity(alpha)
        prop.SetAmbient(0.35)
        prop.SetDiffuse(0.65)
        prop.SetSpecular(0.05)
        ren.AddActor(sa)

        if e["everts"] is not None:
            em = vtk.vtkPolyDataMapper()
            em.SetInputData(_edge_polydata(e["everts"], e["esizes"]))
            em.SetRelativeCoincidentTopologyLineOffsetParameters(-1.0, -1.0)
            ea = vtk.vtkActor()
            ea.SetMapper(em)
            ep = ea.GetProperty()
            ep.SetColor(0, 0, 0)
            ep.SetLineWidth(1.0)
            ep.SetLighting(False)
            ren.AddActor(ea)

    el, az = math.radians(elev), math.radians(azim)
    d = np.array(
        [math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]
    )
    cam = ren.GetActiveCamera()
    cam.SetParallelProjection(True)
    cam.SetFocalPoint(*center)
    cam.SetPosition(*(center + d * diag * 2.0))
    cam.SetViewUp(0, 0, 1)
    cam.SetParallelScale(diag * zoom)
    ren.ResetCameraClippingRange()
    rw.Render()

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.ReadFrontBufferOff()
    w2i.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(out_png))
    writer.SetInputConnection(w2i.GetOutputPort())
    writer.Write()
    return out_png


# Orthographic three-view: camera direction (from focal point toward camera),
# view-up, and the world axis the subjects are spread along so they sit side by
# side on screen rather than behind one another.
THREE_VIEWS = (
    ("TOP", (0, 0, 1), (0, 1, 0), 0),
    ("FRONT", (0, -1, 0), (0, 0, 1), 0),
    ("SIDE", (1, 0, 0), (0, 0, 1), 1),
)


def _text(ren, txt, x, y, size=22, bold=False, colour=(0.09, 0.13, 0.16)):
    import vtk

    a = vtk.vtkTextActor()
    a.SetInput(txt)
    pr = a.GetTextProperty()
    pr.SetFontSize(size)
    pr.SetColor(*colour)
    pr.SetBold(bold)
    pr.SetFontFamilyToArial()
    a.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
    a.SetPosition(x, y)
    ren.AddActor2D(a)


def subject(entries, label):
    """Bundle renderable entries into one movable subject with its extents."""
    allv = np.concatenate([e["verts"] for e in entries])
    return {
        "label": label,
        "entries": entries,
        "lo": allv.min(axis=0),
        "hi": allv.max(axis=0),
    }


def servo_subject(spec):
    """A single servo, rendered in neutral grey rather than assembly colours."""
    servo = SG9Servo(spec=spec)
    vlist, tris = servo.tessellate(TESS_TOL)
    polylines = edge_polylines(servo)
    entry = {
        "verts": np.array([(v.X, v.Y, v.Z) for v in vlist]),
        "faces": np.array(tris),
        "rgb": (0.72, 0.76, 0.80),
        "everts": np.concatenate(polylines) if polylines else None,
        "esizes": [len(pl) for pl in polylines],
    }
    label = (
        f"{spec.name}   {spec.body_length:g} x {spec.body_width:g} "
        f"x {spec.body_height:g} mm"
    )
    return subject([entry], label)


def three_view(subjects, out_png, size=(1500, 1450), gap=18.0):
    """Orthographic TOP / FRONT / SIDE of several subjects, all at one scale.

    Every panel shares a single parallel scale, so sizes are directly
    comparable both between the subjects and between the views.
    """
    import vtk

    vtk.vtkMapper.SetResolveCoincidentTopologyToPolygonOffset()

    def laid_out(axis):
        """Offsets that lay the subjects out along `axis`, centred on 0."""
        widths = [s["hi"][axis] - s["lo"][axis] for s in subjects]
        total = sum(widths) + gap * (len(subjects) - 1)
        offs, cursor = [], -total / 2
        for s, w in zip(subjects, widths):
            o = np.zeros(3)
            o[axis] = cursor - s["lo"][axis]
            offs.append(o)
            cursor += w + gap
        return offs

    # One scale for every panel: whichever view needs the most room sets it.
    scale = 0.0
    for _, d, up, axis in THREE_VIEWS:
        offs = laid_out(axis)
        lo = np.min([s["lo"] + o for s, o in zip(subjects, offs)], axis=0)
        hi = np.max([s["hi"] + o for s, o in zip(subjects, offs)], axis=0)
        right = np.cross(np.array(up, dtype=float), np.array(d, dtype=float))
        span = hi - lo
        aspect = size[0] / (size[1] / len(THREE_VIEWS))
        scale = max(
            scale,
            abs(np.dot(span, np.array(up, dtype=float))) / 2 * 1.35,
            abs(np.dot(span, right)) / 2 * 1.35 / aspect,
        )

    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.SetSize(*size)
    rw.SetMultiSamples(8)

    n = len(THREE_VIEWS)
    for i, (label, d, up, axis) in enumerate(THREE_VIEWS):
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1)
        ren.SetViewport(0.0, 1 - (i + 1) / n, 1.0, 1 - i / n)
        rw.AddRenderer(ren)

        offs = laid_out(axis)
        for subj, o in zip(subjects, offs):
            for e in subj["entries"]:
                sm = vtk.vtkPolyDataMapper()
                sm.SetInputData(_surface_polydata(e["verts"] + o, e["faces"]))
                sa = vtk.vtkActor()
                sa.SetMapper(sm)
                pr = sa.GetProperty()
                pr.SetColor(*e["rgb"])
                pr.SetAmbient(0.45)
                pr.SetDiffuse(0.55)
                pr.SetSpecular(0.0)
                ren.AddActor(sa)

                if e["everts"] is not None:
                    em = vtk.vtkPolyDataMapper()
                    em.SetInputData(_edge_polydata(e["everts"] + o, e["esizes"]))
                    em.SetRelativeCoincidentTopologyLineOffsetParameters(-1.0, -1.0)
                    ea = vtk.vtkActor()
                    ea.SetMapper(em)
                    ep = ea.GetProperty()
                    ep.SetColor(0, 0, 0)
                    ep.SetLineWidth(1.0)
                    ep.SetLighting(False)
                    ren.AddActor(ea)

        lo = np.min([s["lo"] + o for s, o in zip(subjects, offs)], axis=0)
        hi = np.max([s["hi"] + o for s, o in zip(subjects, offs)], axis=0)
        centre = (lo + hi) / 2
        cam = ren.GetActiveCamera()
        cam.SetParallelProjection(True)
        cam.SetFocalPoint(*centre)
        cam.SetPosition(*(centre + np.array(d, dtype=float) * 600.0))
        cam.SetViewUp(*up)
        cam.SetParallelScale(scale)
        ren.ResetCameraClippingRange()

        _text(ren, label, 0.018, 0.86, size=26, bold=True)
        if i == 0:
            for k, subj in enumerate(subjects):
                _text(ren, subj["label"], 0.018, 0.78 - 0.07 * k, size=17)

    rw.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.ReadFrontBufferOff()
    w2i.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(out_png))
    writer.SetInputConnection(w2i.GetOutputPort())
    writer.Write()
    return out_png


VIEWS = {}


def main(out_dir="docs/media"):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    written = []

    sg90 = build_assembly()["parts"]

    # 1. The whole assembly.
    written.append(
        render(scene_from(sg90), out / "view_assembly.png", elev=22, azim=-60)
    )

    # 2. Bearing relief grooves -- look down on the static disc.
    written.append(
        render(
            scene_from(sg90, only={"pan_static_bearing"}),
            out / "view_bearing_grooves.png",
            elev=48,
            azim=-55,
            zoom=0.42,
        )
    )

    # 3. Orthographic three-view of the SG90 against the largest servo that
    #    supplies its own counter-shaft, both at one scale. Picked from the
    #    catalogue rather than named, so it follows the catalogue.
    biggest = max(
        counter_shaft_specs(),
        key=lambda s: s.body_length * s.body_width * s.body_height,
    )
    written.append(
        three_view(
            [servo_subject(SG90), servo_subject(biggest)],
            out / "view_servo_three_view.png",
        )
    )

    # 4. The same two servos, but as complete assemblies. The catalogue's
    #    rear_shaft_length is a short estimate, so override it as elsewhere.
    big = replace(biggest, rear_shaft_length=8.0)
    big_parts = build_assembly(pan_spec=big, tilt_spec=big)["parts"]
    written.append(
        three_view(
            [
                subject(scene_from(sg90), f"{SG90.name} on both axes"),
                subject(scene_from(big_parts), f"{biggest.name} on both axes"),
            ],
            out / "view_assembly_three_view.png",
            size=(1500, 1700),
        )
    )

    # 5. Counter-shaft comparison, both from the +Y side -- the side the
    #    counter-shaft is actually on. The drive horn is on -Y, so the default
    #    hero angle shows the wrong face entirely.
    #
    #    Rendered semi-transparent on purpose: with a rear-shaft servo the shaft
    #    is buried inside the counter plate's bore (it protrudes 4 mm from the
    #    body, the plate starts 0.2 mm off it and is 5.2 mm thick), so an opaque
    #    render shows nothing but a plate with a hole.
    COUNTER_PARTS = {
        "tilt_servo",
        "tilt_yoke",
        "tilt_horn",
        "counter_shaft_rod",
        "upper_pan_bracket",
    }
    # The catalogue's rear_shaft_length values are unverified estimates and are
    # shorter than the geometry requires (the shaft has to cross the bracket
    # wall before reaching the counter plate), so build_assembly rejects them.
    # Override explicitly here rather than letting the render die halfway --
    # which it silently did, leaving two views stale in a commit.
    rear = replace(STS3032_C036, rear_shaft_length=8.0)
    for tag, tilt in (("rod", SG90), ("rear_shaft", rear)):
        parts = build_assembly(pan_spec=SG90, tilt_spec=tilt)["parts"]
        written.append(
            render(
                scene_from(parts, only=COUNTER_PARTS),
                out / f"view_counter_shaft_{tag}.png",
                elev=20,
                azim=72,
                zoom=0.44,
                alpha=0.45,
            )
        )

    # 6. Size comparison: SG90 next to MG996R, same scale, one scene.
    big = build_assembly(pan_spec=MG996R, tilt_spec=MG996R)["parts"]
    gap = 95.0
    written.append(
        render(
            scene_from(sg90) + scene_from(big, offset=(gap, 0, 0)),
            out / "view_size_compare.png",
            elev=16,
            azim=-72,
            zoom=0.50,
        )
    )

    for p in written:
        print(f"  {p}  ({Path(p).stat().st_size / 1024:.0f} KiB)")
    print(f"\n{len(written)} views -> {out.resolve()}/")
    return written


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "docs/media")
