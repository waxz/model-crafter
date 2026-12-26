"""An assembly edited on the server with OpenCascade's XCAF (what model-crafter already reads STEP with): a part deleted, a
sub-assembly moved, the STEP written again with its names."""
import sys, time
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.IFSelect import IFSelect_RetDone
from OCP.gp import gp_Trsf, gp_Vec
from OCP.TopLoc import TopLoc_Location

src, out = sys.argv[1], sys.argv[2]
t0 = time.time()
from OCP.XCAFApp import XCAFApp_Application
doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
XCAFApp_Application.GetApplication_s().InitDocument(doc)
r = STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True)
assert r.ReadFile(src) == IFSelect_RetDone and r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
print(f"read in {time.time() - t0:.1f} s")

def name(lab):
    a = TDataStd_Name()
    return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else ""

def components(lab):
    seq = TDF_LabelSequence(); st.GetComponents_s(lab, seq, False)
    return [seq.Value(i) for i in range(1, seq.Length() + 1)]

def referred(comp):
    from OCP.TDF import TDF_Label
    ref = TDF_Label(); st.GetReferredShape_s(comp, ref); return ref

found = {}
def walk(lab, depth=0):   # every component (placement), by its product's name
    for c in components(lab):
        ref = referred(c)
        found.setdefault(name(ref), []).append((lab, c))
        if st.IsAssembly_s(ref):
            walk(ref, depth + 1)
free = TDF_LabelSequence(); st.GetFreeShapes(free)
top = free.Value(1)
walk(top)
print("products:", len(found), "| components:", sum(len(v) for v in found.values()))
# 1) delete the arm handle (its placement)
# 1) delete the arm handle: its placement, then its definition (else it stays as a free shape and is written at the top)
(parent, comp), = found["01_Arm_Handle"]
proto = referred(comp)
st.RemoveComponent(comp)
users = TDF_LabelSequence(); st.GetUsers_s(proto, users, False)
print("handle definition still used:", users.Length(), "| removed:", st.RemoveShape(proto, True))
# 2) move the gripper 20 mm along x: the same sub-assembly placed again at the new place, the old placement removed
(gparent, gcomp), = found["Gripper"]
gref, loc = referred(gcomp), st.GetLocation_s(gcomp)
tr = gp_Trsf(); tr.SetTranslation(gp_Vec(20.0, 0.0, 0.0))
new = st.AddComponent(gparent, gref, TopLoc_Location(tr).Multiplied(loc))
st.RemoveComponent(gcomp)
st.UpdateAssemblies()
w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True)
assert w.Transfer(doc, STEPControl_AsIs)
assert w.Write(out) == IFSelect_RetDone
print(f"edited and written in {time.time() - t0:.1f} s")
