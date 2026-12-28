"""Assembly edits on the STEP itself, with OpenCascade's XCAF (what the scan reads it with), on the server: no file through the
person's computer.

    python -m model_crafter.assembly_edit SRC.step OUT.step JOB.json      prints one line: RESULT {...}

JOB.json: {"parts": {part id: placement path}, "ops": [...]}; a part's placement path is the scan's (step_parts.xcaf_leaves): the
free shape's entry, then each component's from the top down. The ops, in order:

    {"op": "delete", "ids": [...]}                                   their placements taken out (definitions no longer used too)
    {"op": "move", "ids": [...], "translate": [x, y, z] mm,          a rigid move in the world: the rotation about the axis through
     "rotate": {"axis": [x, y, z], "point": [x, y, z] mm, "deg": a}}   the point first, then the translation
    {"op": "replace", "id": n, "step": path}                         the part's placement keeps its place, its shape is the file's
    {"op": "insert", "step": path, "translate": [x, y, z] mm}        the file's shape added at the top of the assembly

Parts are edited by their placements: when every part under a sub-assembly's placement is chosen, that placement is the one edited
(the sub-assembly moves or goes as a whole). A move re-places the component (the old placement out, a new one in: setting a
component's location alone does not reach the written file); a delete also removes the definitions left unused (else they are
written as loose shapes at the top). RESULT: {deleted: [ids], moved: {id: 4x4 world matrix, mm}, replaced: [ids], inserted: [names],
seconds}: model.py moves the robot's record of the moved parts by these matrices, so the links follow them exactly.
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path


def _doc(path: str):
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)   # (as the scan reads it: the same labels, the same entries)
    rd = STEPCAFControl_Reader()
    rd.SetNameMode(True)
    rd.SetColorMode(True)
    if rd.ReadFile(path) != IFSelect_RetDone or not rd.Transfer(doc):
        raise RuntimeError(f"cannot read {path}")
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def _shape_of(path: str):
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader

    r = STEPControl_Reader()
    if r.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"cannot read {path}")
    r.TransferRoots()
    return r.OneShape()


def _trsf(translate=None, rotate=None):
    """gp_Trsf of a rigid world move (mm): the rotation about the axis through the point, then the translation."""
    import math

    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

    t = gp_Trsf()
    if rotate and float(rotate.get("deg") or 0):
        a, p = rotate.get("axis") or [0, 0, 1], rotate.get("point") or [0, 0, 0]
        t.SetRotation(gp_Ax1(gp_Pnt(*map(float, p)), gp_Dir(*map(float, a))), math.radians(float(rotate["deg"])))
    if translate and any(float(x) for x in translate):
        m = gp_Trsf()
        m.SetTranslation(gp_Vec(*map(float, translate)))
        t = m.Multiplied(t)
    return t


def _matrix(t) -> list:
    return [[t.Value(r, c) for c in range(1, 5)] for r in range(1, 4)] + [[0.0, 0.0, 0.0, 1.0]]


def edit(src: str, out: str, job: dict, log=print) -> dict:
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_Tool
    from OCP.TopLoc import TopLoc_Location
    from OCP.collections import Sequence_TDF_Label

    t0 = time.time()
    doc, st = _doc(src)
    log(f"read in {time.time() - t0:.0f} s")
    data = doc.GetData()
    paths = {int(k): list(v) for k, v in (job.get("parts") or {}).items()}

    def label(entry: str):
        lab = TDF_Label()
        TDF_Tool.Label_s(data, TCollection_AsciiString(entry), lab, False)
        if lab.IsNull():
            raise RuntimeError(f"no label {entry}: the file is not the one scanned")
        return lab

    def referred(comp):
        ref = TDF_Label()
        st.GetReferredShape_s(comp, ref)
        return ref

    def name(lab) -> str:
        n = TDataStd_Name()
        return n.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), n) else ""

    def cover(ids: list[int]) -> list[tuple]:
        """The placements to edit: for each chosen part, its highest placement under which every part is chosen."""
        chosen = {i for i in ids if i in paths and len(paths[i]) > 1}
        if len(chosen) < len(set(ids)):
            raise RuntimeError("a part chosen has no placement in the scan (scan the file again)")
        under: dict[tuple, set] = {}
        for i, p in paths.items():
            for n in range(2, len(p) + 1):
                under.setdefault(tuple(p[:n]), set()).add(i)
        keys = set()
        for i in chosen:   # its highest placement whose parts are all chosen (its own, at least)
            p = paths[i]
            keys.add(next(tuple(p[:n]) for n in range(2, len(p) + 1) if under[tuple(p[:n])] <= chosen))
        keys = sorted(k for k in keys if not any(k[:m] in keys for m in range(2, len(k))))
        for k in keys:
            alone(k)
        return keys

    def alone(key: tuple) -> None:
        """A placement inside a sub-assembly that is itself placed more than once is one and the same in all its copies: refused, as the
        edit would change the others too without a word."""
        copies = {tuple(p[:p.index(key[-1]) + 1]) for p in paths.values() if key[-1] in p}
        if len(copies) > 1:
            raise RuntimeError(f"{name(label(key[-1])) or 'a part chosen'} is inside a sub-assembly placed {len(copies)} times: an edit here would change every copy. Choose the whole sub-assembly")

    def world(chain: tuple):
        """The world location of the assembly a placement is in (the components above it, composed)."""
        loc = TopLoc_Location()
        for e in chain[1:-1]:
            loc = loc.Multiplied(st.GetLocation_s(label(e)))
        return loc

    def prune(proto):
        """A definition no placement uses any more, and the ones under it: removed."""
        users = Sequence_TDF_Label()
        st.GetUsers_s(proto, users, False)
        if users.Length() == 0 and not proto.IsNull():
            subs = []
            if st.IsAssembly_s(proto):
                comps = Sequence_TDF_Label()
                st.GetComponents_s(proto, comps)
                subs = [referred(comps.Value(k)) for k in range(1, comps.Length() + 1)]
            st.RemoveShape(proto, True)
            for s_ in subs:
                prune(s_)

    def under_ids(key: tuple) -> list[int]:
        return sorted(i for i, p in paths.items() if tuple(p[:len(key)]) == key)

    res = {"deleted": [], "moved": {}, "replaced": [], "inserted": []}
    gone: set = set()
    changed: list = []   # (the assemblies edited)
    for op in job.get("ops") or []:
        kind = op.get("op")
        if kind == "delete":
            for key in cover([int(i) for i in op.get("ids") or []]):
                comp = label(key[-1])
                proto = referred(comp)
                st.RemoveComponent(comp)
                prune(proto)
                res["deleted"] += under_ids(key)
                gone.add(key)
            log(f"deleted {len(res['deleted'])} parts")
        elif kind == "move":
            t = _trsf(op.get("translate"), op.get("rotate"))
            T = TopLoc_Location(t)
            for key in cover([int(i) for i in op.get("ids") or []]):
                comp = label(key[-1])
                parent = comp.Father()
                changed.append(parent)
                P = world(key)
                new_loc = P.Inverted().Multiplied(T).Multiplied(P).Multiplied(st.GetLocation_s(comp))
                proto, nm = referred(comp), name(comp)
                new = st.AddComponent(parent, proto, new_loc)
                if nm:
                    TDataStd_Name.Set_s(new, TCollection_ExtendedString(nm))
                st.RemoveComponent(comp)
                for i in under_ids(key):
                    res["moved"][str(i)] = _matrix(t)
            log(f"moved {len(res['moved'])} parts")
        elif kind == "replace":
            i = int(op["id"])
            if i not in paths or len(paths[i]) < 2:
                raise RuntimeError("the part to replace has no placement in the scan")
            alone(tuple(paths[i]))
            comp = label(paths[i][-1])
            changed.append(comp.Father())
            parent, loc, old = comp.Father(), st.GetLocation_s(comp), referred(comp)
            proto = st.AddShape(_shape_of(op["step"]), False)
            TDataStd_Name.Set_s(proto, TCollection_ExtendedString(Path(op["step"]).stem))
            st.AddComponent(parent, proto, loc)
            st.RemoveComponent(comp)
            prune(old)
            res["replaced"].append(i)
            log(f"replaced part {i} by {Path(op['step']).name}")
        elif kind == "insert":
            free = Sequence_TDF_Label()
            st.GetFreeShapes(free)
            top = free.Value(1)
            proto = st.AddShape(_shape_of(op["step"]), False)
            TDataStd_Name.Set_s(proto, TCollection_ExtendedString(Path(op["step"]).stem))
            st.AddComponent(top, proto, TopLoc_Location(_trsf(op.get("translate"))))
            res["inserted"].append(Path(op["step"]).stem)
            log(f"inserted {Path(op['step']).name}")
        else:
            raise RuntimeError(f"unknown edit {kind}")
    # OpenCascade makes an assembly's shape again only when it sees its components changed, and a sub-assembly placed elsewhere is not
    # seen (the file was written with it where it was): a small box put into each edited assembly and taken out again makes it look.
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox

    if changed:
        box = st.AddShape(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape(), False)
        tmp = [st.AddComponent(a, box, TopLoc_Location()) for a in changed]
        st.UpdateAssemblies()
        for c in tmp:
            st.RemoveComponent(c)
        st.RemoveShape(box, True)
    st.UpdateAssemblies()
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.SetColorMode(True)
    if not w.Transfer(doc, STEPControl_AsIs) or w.Write(out) != IFSelect_RetDone:
        raise RuntimeError("the edited assembly could not be written")
    res["seconds"] = round(time.time() - t0, 1)
    log(f"written in {res['seconds']} s")
    return res


if __name__ == "__main__":
    a = sys.argv[1:]
    try:
        r = edit(a[0], a[1], json.loads(Path(a[2]).read_text()), log=lambda s: print(s, flush=True))
        print("RESULT " + json.dumps(r), flush=True)
    except Exception as e:  # noqa: BLE001
        print("RESULT " + json.dumps({"error": f"{type(e).__name__}: {e}"}), flush=True)
