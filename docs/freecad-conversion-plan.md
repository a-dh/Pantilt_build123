# FreeCAD conversion plan

Generate `pantilt.FCStd` — a **parametric** FreeCAD 1.1 document with a
Spreadsheet-driven feature tree and Assembly-workbench pan/tilt joints — from the
build123d model, which **stays the master**.

| Decision | Choice |
|---|---|
| Model form | Scripted parametric FCStd: `Part` primitives + booleans, dimensions bound to a `Spreadsheet` |
| Source of truth | build123d remains master; the FCStd is a generated companion |
| Kinematics | Assembly WB `Revolute` joints for pan and tilt |

---

## 1. Reconnaissance — verified, not assumed

Everything below was executed against this machine before planning.

| Fact | Result |
|---|---|
| FreeCAD version | **1.1.1** (snap `freecad`, rev 2337), Python **3.12.3** |
| Headless scripting | `snap run freecad.cmd /abs/path/script.py` — works |
| Spreadsheet expressions headless | Works, and **propagate on param change** (`wall_t` 2.5→3.0 updated bound dims) |
| Polygon face + extrude (the horn arm) | Works — `Part.makePolygon` → `Part.Face` → `.extrude()` |
| STEP import | Works (`Part.insert`; `ImportGui` is GUI-only) |
| `Assembly::AssemblyObject` headless | Creatable |
| Assembly **joints** headless | **Works** — with a PySide/pivy shim (see §5). MbD solver ran: `SOLVE OK` |
| Colours headless | **Not possible.** `FreeCAD.GuiUp == 0`, `obj.ViewObject is None`, and a headless-saved `.FCStd` contains **no `GuiDocument.xml`** |
| Snap confinement | **Hidden dirs are unreadable.** A script under `~/.claude/...` cannot be opened by FreeCAD; all paths must be non-hidden |
| Python split | venv is **3.14.4**, FreeCAD is **3.12.3** — build123d and FreeCAD **cannot share a process** |

### Why this port is tractable

The model is **100% primitives and booleans** — `Box`, `Cylinder`, one extruded
trapezoid, and unions/cuts. No fillets, chamfers, lofts, or sweeps. Every
build123d feature has a direct `Part::Box` / `Part::Cylinder` / `Part::Cut` /
`Part::MultiFuse` counterpart. There is nothing in the model that FreeCAD's Part
workbench cannot express natively.

---

## 2. The one real blocker: query-derived dimensions

`pan_tilt_assembly.py` derives many dimensions by **interrogating geometry** —
e.g. `servo1.faces().filter_by(Axis.Z).sort_by(Axis.Z)[-1].center().Z`. A FreeCAD
expression cannot run a face query. Each of these must become a closed-form
expression before the tree can be parametric.

This is the prerequisite work, and it is worth doing regardless: it makes the
build123d model's dimension chain explicit instead of emergent.

| Current derivation | Value | Closed form |
|---|---|---|
| `top_of_mount_face.center().Z` → `plate_z` | 6.5 | `-servo_height/2 + ear_height_pos + ear_thickness/2` |
| `servo1.bounding_box().diagonal` → `plate_size` | 53.226 | **Promote to an explicit parameter** — see below |
| `ub_top_z` / `s2_bot_z` (servo2 snap) | 14.0 | `plate_z + 2.5 + 2.5 + 2.5` |
| `s2_bb` centre X → `s2_cx` | 20.2 | `shaft_center_x + gear_cover_clearance_radius + 0.2 + servo_width/2` |
| `shaft_axis_z` | 30.0 | `s2_bb.min.Z + shaft_center_x + servo_length/2` |
| `servo2_gear_cover_top_y` | −16.5 | already closed form |
| `top_of_shaft` (`pan_tilt_assembly.py:27`) | — | **dead code — assigned, never read. Delete.** |

### `plate_size` is silently coupled to the cable stub

`plate_size` is the bounding-box diagonal of the *whole servo* — which includes
the decorative 3-conductor cable stub added in `4ef2816`. Measured:

```
with cable stub      bbox (40, 12, 33)   diagonal = 53.226
cable_stub_length=0  bbox (38, 12, 33)   diagonal = 51.740
```

So a cosmetic cable model inflates the host plate **and both bearing discs** by
1.49 mm of diameter. That works against `CLAUDE.md` priority #2 (X/Y
compactness), and it will keep drifting every time the servo model gains a
detail. **Recommendation: make `plate_size` an explicit parameter** during
Phase 0, seeded at its current 53.226 so the port is a provable no-op, then tune
it deliberately as a separate change.

---

## 3. Target repository layout

```
src/pantilt_build123d/
  params.py                NEW   single source of truth: base + derived params
  sg9_servo.py             edit  read from params.py
  sg9_servo_horn.py        edit  read from params.py
  pan_tilt_assembly.py     edit  read from params.py; drop face-query derivations
  freecad/                 NEW   the generator (runs under FreeCAD's python)
    __init__.py
    shim.py                      stub PySide/pivy so JointObject imports headless
    doc.py                       Spreadsheet + primitive/placement helpers
    parts.py                     per-part feature trees
    assembly.py                  Assembly object + grounded/pan/tilt joints
export_freecad.py          NEW   entry point
tests/test_freecad_parity.py NEW verification harness
```

`params.py` must stay **dependency-free** (plain floats and arithmetic, no
`build123d` import) so FreeCAD's 3.12 interpreter can import it directly. That is
what keeps the two models from drifting.

---

## 4. Placement mapping rules

build123d builds a shape in a local frame, then applies `rotate` ∘ `move`.
FreeCAD's `Placement` maps local `v → R·v + Base`. These compose identically, so
the mapping is mechanical:

| build123d | FreeCAD `Placement.Base` |
|---|---|
| `Box(L,W,H)` at `(x,y,z)` (default all-CENTER) | `(x-L/2, y-W/2, z-H/2)` |
| `Box(..., align=(CENTER,CENTER,MIN))` at `(x,y,z)` | `(x-L/2, y-W/2, z)` |
| `Box(..., align=(MIN,MIN,CENTER))` at `(x,y,z)` | `(x, y, z-H/2)` |
| `Cylinder(r,h, align=(CENTER,CENTER,MIN))` at `(x,y,z)` | `(x, y, z)` — direct |
| `Cylinder(r,h)` (default CENTER) at `(x,y,z)` | `(x, y, z-H/2)` |
| `.rotate(Axis.X, -90)` then `.move(p)` | `Placement(p, Rotation(Vector(1,0,0), -90))` |

The `-L/2` style offsets must themselves be **expressions**, not baked numbers,
or the tree stops being parametric the moment a param changes.

---

## 5. The Assembly-joint shim

`JointObject.py` is importable headless once its GUI-only module imports are
stubbed. The snap's console `PySide6` is **ABI-broken** (`undefined symbol:
_ZN14QObjectPrivateC2E...`), so the stub must be forced into `sys.modules`
*unconditionally* — a `try: import PySide` guard silently succeeds and then fails
deeper. Modules to stub: `PySide`, `PySide.QtCore` (needs `QT_TRANSLATE_NOOP`,
`QObject`), `PySide.QtGui`, `PySide.QtWidgets`, `pivy.coin`, `SoSwitchMarker`.

`JointObject.Joint` itself — the data-side proxy — is GUI-free in its logic. Only
`ViewProviderJoint` and the task panels need Qt, and neither is touched when
creating a joint programmatically.

### Pin the axes; don't trust face names

Setting `Reference1 = (obj, ["Face6"])` and letting FreeCAD derive the placement
is the standard **topological naming** trap: `Face6` of `upper_pan_bracket` will
mean something else as soon as the boolean tree changes. Verified working
alternative:

```python
j.Reference1 = (part_a, ["Face6"])   # still needed: tells the solver what is joined
j.Reference2 = (part_b, ["Face3"])
j.Detach1 = j.Detach2 = True          # stop FreeCAD recomputing the placement
j.Placement1 = <axis frame in part_a's local coords>
j.Placement2 = <axis frame in part_b's local coords>
```

With `Detach` set, the pinned placements survive `asm.solve()` and the face names
become non-load-bearing. Placements are **local** to each referenced object, so
compute `inverse(part.Placement) * world_axis_placement`.

### Joint frames (from the live build123d model)

```
pan_joint    position (5, 0, 21.5)        orientation (0, 0, 0)      axis +Z
tilt_joint   position (20.2, -21.5, 30)   orientation (-90, 0, 0)    axis +Y
```

A −90° rotation about X maps local +Z → world +Y, which matches the tilt axis.
Ground `pan_servo` with a `GroundedJoint` so the solver has a fixed base.

**Caveat:** `EnableAngle` does not exist on a 1.1 `Revolute` joint — these are
free-dragging joints, not scripted actuators. Driving a pose from a script means
writing part `Placement`s directly. Note this in the README so the FCStd isn't
mistaken for a replacement for `animate_joints.py`.

---

## 6. Phases

### Phase 0 — Extract the parameter model *(build123d side; prerequisite)*
Create `params.py`; replace every query-derived dimension in §2 with its closed
form; promote `plate_size`; delete the dead `top_of_shaft`. **Acceptance: every
existing part's volume, bbox and centre of mass are bit-identical to the table in
§7** — this phase must be a provable no-op.

### Phase 1 — Document scaffolding
`Params` spreadsheet with an alias per base parameter; helpers for
expression-bound boxes/cylinders and for the §4 placement offsets.
*Acceptance: a two-primitive throwaway doc round-trips a param change.*

### Phase 2 — Port the parts
Ascending complexity, each verified against §7 before moving on:

| Part | Features | Notes |
|---|---|---|
| `counter_shaft_rod` | 1 | trivial |
| `host_plate` | 2 | Box − servo body |
| `pan_static_bearing` | 3 | Cylinder − bore − servo body |
| `sg9_servo_horn` | ~9 | trapezoid needs `Part.Face`; hub + arm + cap − 3 bores − 3 holes |
| `SG9ServoHornPocket` | ~4 | same profile, clearance-offset |
| `tilt_yoke` | ~6 | 3 boxes − horn pocket − rod bore |
| `sg9_servo` | ~35 | mostly the **25 spline teeth** — see below |
| `upper_pan_bracket` | ~14 | the hard one: bearing + buildup + bracket + boss, five cutters |

Group each part's cutters into one `Part::MultiFuse` before a single `Part::Cut`,
so the tree reads as *solid − cutters* rather than a chain of nested cuts.

**Simplify the servo splines.** 25 fused cylinders is a slow recompute for detail
that is invisible at assembly scale and irrelevant to every printed part. Model
the shaft as a plain cylinder in the FreeCAD doc and record the deviation.

### Phase 3 — Assembly and joints
Assembly object, all parts added, `pan_servo` grounded, pan + tilt revolute joints
with pinned placements per §5. *Acceptance: `asm.solve()` succeeds and no part
moves from its as-built position.*

### Phase 4 — Colours *(scoped spike, may be dropped)*
Headless output is uniformly grey. Three options:

1. **Post-process the `.FCStd` zip** — inject a hand-built `GuiDocument.xml`.
   Deterministic and headless, but hand-writing FreeCAD-internal view-provider
   XML is fragile across versions.
2. **A second GUI pass** — a small macro run under `snap run freecad`. Reliable,
   but needs a display and is awkward to automate.
3. **Skip** — colour by hand once, in the GUI.

Recommend time-boxing option 1 to a short spike; fall back to 3. Colour is
cosmetic and must not block Phases 0–3.

### Phase 5 — Parity harness
`tests/test_freecad_parity.py`. Because the two Pythons cannot share a process,
use a **JSON handoff**: the build123d side dumps per-part metrics, the FreeCAD
script dumps its own, and the test compares them.

> **Gotcha:** `Part.volume` returns **0** for the `SG9Servo` and `SG9ServoHorn`
> subclasses even though the wrapped shape is a valid solid with real volume
> (verified: `SG9Servo.volume == 0` but `sum(s.volume for s in p.solids()) ==
> 7232.772`). The harness must use `sum(s.volume for s in part.solids())`.

### Phase 6 — Wire-up
`export_freecad.py`, a README section, and `.gitignore` for `*.FCStd`
(regenerable, consistent with how STEP/3MF/STL are treated today). Document the
snap's hidden-directory restriction on output paths.

---

## 7. Acceptance criteria — live build123d values

The port is correct when every part matches these. Tolerance: volume and centre
of mass within 1e-6 relative, bbox within 1e-9 (both sides are OCCT, so agreement
should be near-exact; boolean ordering may perturb the last digits).

| Part | Volume mm³ | bbox min | bbox max |
|---|---|---|---|
| `pan_servo` | 7232.772 † | (−19.00, −6.00, −11.50) | (21.00, 6.00, 21.50) |
| `tilt_servo` | 7047.055 † | (14.20, −21.50, 14.00) | (26.20, 11.50, 46.00) |
| `host_plate` | 6422.500 | (−21.61, −26.61, 6.50) | (31.61, 26.61, 9.00) |
| `pan_static_bearing` | 4865.978 | (−21.61, −26.61, 9.00) | (31.61, 26.61, 11.50) |
| `upper_pan_bracket` | 12943.205 | (−21.61, −26.61, 11.50) | (31.61, 26.61, 42.50) |
| `pan_horn` | 431.447 † | (1.00, −4.00, 16.50) | (9.00, 19.00, 24.00) |
| `counter_shaft_rod` | 81.996 | (18.70, 11.60, 28.50) | (21.70, 23.20, 31.50) |
| `tilt_horn` | 431.447 † | (1.20, −24.00, 26.00) | (24.20, −16.50, 34.00) |
| `tilt_yoke` | 5490.387 | (−14.80, −24.00, 25.00) | (25.20, 22.70, 35.00) |

† via `sum(s.solids())` — see the Phase 5 gotcha. Servo volumes will **not** match
if the spline simplification of Phase 2 is taken; record the expected delta
instead of asserting equality.

The four printed parts — `host_plate`, `pan_static_bearing`,
`upper_pan_bracket`, `tilt_yoke` — are the ones that must match exactly. The
servos and horns are bought parts; their *placement* matters, their internal
detail does not.

---

## 8. Risks

| Risk | Severity | Mitigation |
|---|---|---|
| **Model drift** — FreeCAD tree silently diverges from build123d | High | Shared dependency-free `params.py`; parity harness in CI |
| **PySide shim is unsupported** — depends on `JointObject` internals and a snap ABI bug | Medium | Isolate in one `shim.py`; parity test fails loudly on FreeCAD upgrade |
| **Two Pythons** (3.14.4 vs 3.12.3) | Medium | JSON handoff; keep `params.py` import-clean |
| **Generated vs hand-edited FCStd** — regeneration destroys GUI edits | Medium | See §9 |
| Colours need a GUI | Low | Phase 4 is optional and isolated |
| Topological naming in joint references | Low | Pinned `Placement1/2` with `Detach` (verified) |
| 25-tooth spline recompute cost | Low | Simplify; record the deviation |

---

## 9. Workflow tension worth deciding now

You want a parametric FreeCAD document you can *edit*, but build123d is master —
so regenerating overwrites anything done in the GUI. Recommended resolution:

**Treat the FCStd as read-mostly, with the Spreadsheet as the sanctioned edit
surface.** Explore dimension changes by editing `Params` in FreeCAD and
recomputing; when a change is confirmed, port that number back to `params.py` and
regenerate. Feature-tree edits in the GUI are throwaway by construction.

If that friction proves annoying, the natural follow-on is a
`--params-from-fcstd` reverse step that reads the Spreadsheet back into
`params.py` — worth building only once the round-trip actually hurts.

---

## 10. Suggested order of work

1. **Phase 0** — highest value, lowest risk, and it improves the build123d model
   whether or not the rest ships.
2. **Phase 1 + 5** together — scaffolding plus the parity harness, so every
   subsequent part is verified the moment it is ported.
3. **Phase 2** — parts in the ascending-complexity order above.
4. **Phase 3** — joints.
5. **Phase 6** — wire-up.
6. **Phase 4** — colours, last, and droppable.

Phases 0 and 1+5 are the ones that determine whether this stays maintainable.
Everything after them is mechanical.
