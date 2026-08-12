"""Spike: prove FreeCAD Assembly joints can be created headlessly.

Backs section 5 of docs/freecad-conversion-plan.md. Not part of the build.

    snap run freecad.cmd /abs/path/to/freecad_joint_shim_spike.py

Verified on FreeCAD 1.1.1 (snap rev 2337, Python 3.12.3). Demonstrates:
  - the PySide/pivy stubs needed to import JointObject without a GUI
    (the snap's console PySide6 is ABI-broken, so the stub must be forced
    into sys.modules unconditionally -- `try: import PySide` succeeds and
    then fails deeper on `from PySide6.QtCore import *`)
  - a Revolute joint with Detach1/2 + explicit Placement1/2, which pins the
    axis and survives asm.solve(), so fragile face names like "Face6" stay
    non-load-bearing

Expected output:
    PINNED P1: Vector (15.0, 15.0, 5.0) P2: Vector (0.0, 0.0, 0.0)
    ROTOR AFTER SOLVE: Vector (15.0, 15.0, 5.0)
    HAS_ANGLE_PROP: False True      <- no EnableAngle on a 1.1 Revolute
    SAVED

NOTE: snap confinement cannot read hidden directories -- keep this file and
its output path out of ~/.claude/, ~/.cache/, etc.
"""

import sys, types
def stub(n, **a):
    m=types.ModuleType(n); [setattr(m,k,v) for k,v in a.items()]; sys.modules[n]=m; return m
class _Q:
    def __init__(self,*a,**k): pass
qc=stub("PySide.QtCore",QT_TRANSLATE_NOOP=lambda c,t:t,QObject=_Q,Qt=object,Signal=lambda *a,**k:None)
ps=stub("PySide"); ps.QtCore=qc
stub("PySide.QtGui"); stub("PySide.QtWidgets")
class _C:
    def __getattr__(s,n): return type(n,(object,),{"__init__":lambda s,*a,**k:None})
c=_C(); pv=stub("pivy"); sys.modules["pivy.coin"]=c; pv.coin=c
stub("SoSwitchMarker", SoSwitchMarker=object)

import FreeCAD as App, JointObject
doc=App.newDocument("asm2")
asm=doc.addObject("Assembly::AssemblyObject","Assembly")
b1=doc.addObject("Part::Box","Base"); b1.Length=30;b1.Width=30;b1.Height=5
b2=doc.addObject("Part::Cylinder","Rotor"); b2.Radius=5;b2.Height=20
b2.Placement=App.Placement(App.Vector(15,15,5),App.Rotation())
asm.addObject(b1); asm.addObject(b2); doc.recompute()

j=doc.addObject("App::FeaturePython","PanJoint"); asm.addObject(j)
JointObject.Joint(j, JointObject.JointTypes.index("Revolute"))
j.Reference1=(b1,["Face6"]); j.Reference2=(b2,["Face3"])
# pin the axis explicitly instead of trusting face-derived placement
j.Detach1=True; j.Detach2=True
j.Placement1=App.Placement(App.Vector(15,15,5), App.Rotation())
j.Placement2=App.Placement(App.Vector(0,0,0), App.Rotation())
doc.recompute(); asm.solve()
print("PINNED P1:", j.Placement1.Base, "P2:", j.Placement2.Base)
print("ROTOR AFTER SOLVE:", b2.Placement.Base)
print("HAS_ANGLE_PROP:", hasattr(j,"EnableAngle"), hasattr(j,"Angle"))
if hasattr(j,"EnableAngle"):
    j.EnableAngle=True; j.Angle=35.0; doc.recompute(); asm.solve()
    print("DRIVEN ANGLE:", j.Angle, "-> rotor rot:", b2.Placement.Rotation.Angle*57.2958)
doc.saveAs("/tmp/asm2.FCStd"); print("SAVED")
