"""Assembly edits on the STEP itself, with OpenCascade's XCAF (what the scan reads it with), on the server: no file through the
person's computer.

    python -m model_crafter.assembly_edit SRC.step OUT.step JOB.json      prints one line: RESULT {...}
    python -m model_crafter.assembly_edit --take SRC.step OUT.step JOB.json    only JOB's "ids" written, where they are in the
                                        assembly, each named NAME__p<id> (to be edited elsewhere and put back by "reshape")

JOB.json: {"parts": {part id: placement path}, "ops": [...]}; a part's placement path is the scan's (step_parts.xcaf_leaves): the
free shape's entry, then each component's from the top down. The ops, in order:

    {"op": "delete", "ids": [...]}                                   their placements taken out (definitions no longer used too)
    {"op": "move", "ids": [...], "translate": [x, y, z] mm,          a rigid move in the world: the rotation about the axis through
     "rotate": {"axis": [x, y, z], "point": [x, y, z] mm, "deg": a}}   the point first, then the translation; or "matrix": 3x4, mm
    {"op": "replace", "id": n, "step": path}                         the part's placement keeps its place, its shape is the file's
    {"op": "reshape", "ids": [...], "step": path}                    those parts back from an editor (--take wrote them): the ones
                                        whose shape changed get the new shape in their old placement, under their old name and
                                        colour; one not in the file is deleted; a part of no such name is new, added at the top
     or "files": {id: path}                                          the same, a file a part (its shape in the assembly's place)
    {"op": "insert", "step": path, "translate": [x, y, z] mm, "name"?}  the file's shape added at the top of the assembly

Parts are edited by their placements: when every part under a sub-assembly's placement is chosen, that placement is the one edited
(the sub-assembly moves or goes as a whole). A move re-places the component (the old placement out, a new one in: setting a
component's location alone does not reach the written file); a delete also removes the definitions left unused (else they are
written as loose shapes at the top). RESULT: {deleted: [ids], moved: {id: 4x4 world matrix, mm}, replaced: [ids], inserted: [names],
seconds}: model.py moves the robot's record of the moved parts by these matrices, so the links follow them exactly.
"""
from __future__ import annotations

import json
import re
import sys
import time
from pathlib import Path


def _doc(path: str):
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader

    doc, st = _empty()   # (as the scan reads it: the same labels, the same entries)
    rd = STEPCAFControl_Reader()
    rd.SetNameMode(True)
    rd.SetColorMode(True)
    if rd.ReadFile(path) != IFSelect_RetDone or not rd.Transfer(doc):
        raise RuntimeError(f"cannot read {path}")
    return doc, st


def _empty():
    """A new document and its shape tool."""
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    XCAFApp_Application.GetApplication_s().NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def close_all(keep=None) -> None:
    """The documents of this process let go, but `keep` (OpenCascade's application holds every one it made until it is told)."""
    from OCP.XCAFApp import XCAFApp_Application

    app = XCAFApp_Application.GetApplication_s()
    for k in range(app.NbDocuments(), 0, -1):
        d = app.GetDocument(k)
        if d is not None and d is not keep:
            app.Close(d)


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


def _rigid(m):
    """A rigid move from its 3x4 matrix, mm (refused when it is not one: a mirror, a scale)."""
    import numpy as np
    from OCP.gp import gp_Trsf

    M = np.asarray(m, float)
    if M.shape not in ((3, 4), (4, 4)) or not np.isfinite(M).all():
        raise RuntimeError("a move's matrix is 3x4")
    R = M[:3, :3]
    if not np.allclose(R @ R.T, np.eye(3), atol=1e-6) or np.linalg.det(R) < 0:
        raise RuntimeError("a part was mirrored or scaled: only moves and turns are taken over")
    t = gp_Trsf()
    t.SetValues(*[float(x) for x in M[:3].ravel()])
    return t


def _matrix(t) -> list:
    return [[t.Value(r, c) for c in range(1, 5)] for r in range(1, 4)] + [[0.0, 0.0, 0.0, 1.0]]


def _write(doc, out: str) -> None:
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs

    w = STEPCAFControl_Writer()
    # each edge's curve only in space, not also on its two faces (made again when read): the reBot 33 MB instead of 81, as exact
    Interface_Static.SetIVal_s("write.surfacecurve.mode", 0)
    w.SetNameMode(True)
    w.SetColorMode(True)
    if not w.Transfer(doc, STEPControl_AsIs) or w.Write(out) != IFSelect_RetDone:
        raise RuntimeError(f"{Path(out).name} could not be written")


def _props(sh) -> tuple:
    """(volume mm³, area mm², the surface's centre) of a shape, exact."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    v, a = GProp_GProps(), GProp_GProps()
    BRepGProp.VolumeProperties_s(sh, v)
    BRepGProp.SurfaceProperties_s(sh, a)
    c = a.CentreOfMass()
    return v.Mass(), a.Mass(), (c.X(), c.Y(), c.Z())


def _same(a, b) -> bool:
    """The same shape in the same place, but for what writing a STEP again does to the numbers."""
    (va, sa, ca), (vb, sb, cb) = _props(a), _props(b)
    return abs(va - vb) <= 1e-6 * abs(va) + 1e-3 and abs(sa - sb) <= 1e-6 * abs(sa) + 1e-3 and max(abs(x - y) for x, y in zip(ca, cb)) <= 1e-3


def _corners(sh):
    """The shape's vertices, sorted: they tell a turned or mirrored feature that leaves volume, area and centre as they were."""
    import numpy as np
    from OCP.BRep import BRep_Tool
    from OCP.TopAbs import TopAbs_ShapeEnum
    from OCP.TopExp import TopExp
    from OCP.TopoDS import TopoDS
    from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as Map

    m = Map()
    TopExp.MapShapes_s(sh, TopAbs_ShapeEnum.TopAbs_VERTEX, m)
    pts = [BRep_Tool.Pnt_s(TopoDS.Vertex(m.FindKey(k))) for k in range(1, m.Extent() + 1)]
    return np.array([(p.X(), p.Y(), p.Z()) for p in pts]).reshape(-1, 3)


def _twin(a, b, many: bool = False) -> bool:
    """The same shape in the same place, its corners too: one definition can serve for both. many: the answer for a shape with too
    many corners to compare."""
    import numpy as np

    if not _same(a, b):
        return False
    p, q = _corners(a), _corners(b)
    if len(p) != len(q):
        return False
    if len(p) > 4000:
        return many
    d = np.linalg.norm(p[:, None] - q[None], axis=2) if len(p) else np.zeros((0, 0))
    return not len(p) or bool(max(d.min(0).max(), d.min(1).max()) <= 1e-3)


def _one(shapes: list, loc=None):
    """The shapes as one, moved by a location: a compound that has no location itself (a definition whose own shape is placed is
    written without its name)."""
    from OCP.BRep import BRep_Builder
    from OCP.TopoDS import TopoDS_Compound

    c, b = TopoDS_Compound(), BRep_Builder()
    b.MakeCompound(c)
    for s in shapes:
        b.Add(c, s.Moved(loc) if loc is not None else s)
    return c


def _several_copies(paths: dict, key: tuple) -> int:
    """How many placements of the assembly show this one (a part inside a sub-assembly that is placed more than once)."""
    return len({tuple(p[:p.index(key[-1]) + 1]) for p in paths.values() if key[-1] in p})


TAG = re.compile(r"__p(\d+)")


def take(src: str, out: str, job: dict, log=print, opened=None) -> dict:
    """The chosen parts alone, where they are in the assembly, each under its name and its id."""
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location

    from model_crafter.step_parts import xcaf_leaves

    t0 = time.time()
    paths = {int(k): list(v) for k, v in (job.get("parts") or {}).items()}
    by = {tuple(p): i for i, p in paths.items()}
    want = {int(i) for i in job.get("ids") or []}
    if not want or any(len(paths.get(i, [])) < 2 for i in want):
        raise RuntimeError("the file is one part, or a chosen part has no placement in it: edit the whole STEP")
    _doc_src, st = opened or _doc(src)   # (opened: the file as worker.py has it in memory)
    new, to = _empty()
    named = lambda lab, n: TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n))   # noqa: E731
    top, done = to.NewShape(), set()
    named(top, "PARTS")
    for nm, _group, sh, chain in xcaf_leaves(st):
        i = by.get(tuple(chain))
        if i not in want or i in done:
            continue
        if _several_copies(paths, tuple(chain)) > 1:   # (told now, not after the work in the editor)
            raise RuntimeError(f"{nm or 'a chosen part'} is inside a sub-assembly placed more than once: an edit would change every copy. Edit the whole STEP")
        lab = to.AddShape(_one([sh]), False)
        named(lab, f"{nm or 'part'}__p{i}")
        named(to.AddComponent(top, lab, TopLoc_Location()), f"{nm or 'part'}__p{i}")
        done.add(i)
    if done != want:
        raise RuntimeError("a chosen part is not in the file: open the file again")
    to.UpdateAssemblies()
    _write(new, out)
    log(f"{len(done)} parts written in {time.time() - t0:.0f} s")
    return {"parts": len(done), "bytes": Path(out).stat().st_size, "seconds": round(time.time() - t0, 1)}


def edit(src: str, out: str, job: dict, log=print, opened=None) -> dict:
    from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_Tool
    from OCP.TopLoc import TopLoc_Location
    from OCP.collections import Sequence_TDF_Label

    t0 = time.time()
    doc, st = opened or _doc(src)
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
        copies = _several_copies(paths, key)
        if copies > 1:
            raise RuntimeError(f"{name(label(key[-1])) or 'a part chosen'} is inside a sub-assembly placed {copies} times: an edit here would change every copy. Choose the whole sub-assembly")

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

    def reshape(ids: list[int], step: str | None, files: dict | None = None) -> None:
        from OCP.Bnd import Bnd_Box
        from OCP.BRepBndLib import BRepBndLib
        from OCP.Quantity import Quantity_Color
        from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

        from model_crafter.step_parts import xcaf_leaves

        back, new = {i: [_shape_of(f)] for i, f in (files or {}).items()}, []
        _d, st2 = _doc(step) if step else (None, None)   # (the document held: its tool is empty without it)
        for nm, group, sh, _chain in xcaf_leaves(st2) if step else ():
            tag = [int(x) for x in TAG.findall(f"{group} / {nm}") if int(x) in ids]
            if tag:
                back.setdefault(tag[-1], []).append(sh)   # (a part of several solids comes back as several)
            else:
                new.append((nm, sh))
        if not back:
            raise RuntimeError("none of the parts came back under its name (NAME__p…): keep the components' names in the editor")
        for i in ids:
            alone(tuple(paths[i]))
        colours = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
        same, made = 0, {}   # {the definition a part had: [(its new shape, the new definition)]}: equal copies go on sharing one
        for i in sorted(back):
            key, sh = tuple(paths[i]), _one(back[i])
            comp = label(key[-1])
            here = world(key).Multiplied(st.GetLocation_s(comp))
            old = referred(comp)
            if _twin(st.GetShape_s(old).Moved(here), sh, True):
                same += 1
                continue
            parent, loc, nm, nm0 = comp.Father(), st.GetLocation_s(comp), name(comp), name(old)
            own, had = _one(back[i], here.Inverted()), made.setdefault(old.Tag(), [])
            proto = next((q for s_, q in had if _twin(s_, own)), None)
            if proto is None:
                proto = st.AddShape(own, False)
                had.append((own, proto))
                TDataStd_Name.Set_s(proto, TCollection_ExtendedString(nm0 or nm or f"part{i}"))
                for kind_ in (XCAFDoc_ColorType.XCAFDoc_ColorGen, XCAFDoc_ColorType.XCAFDoc_ColorSurf):
                    c = Quantity_Color()
                    if colours.GetColor_s(old, kind_, c):
                        colours.SetColor(proto, c, kind_)
            placed = st.AddComponent(parent, proto, loc)
            if nm:
                TDataStd_Name.Set_s(placed, TCollection_ExtendedString(nm))
            changed.append(parent)
            st.RemoveComponent(comp)
            prune(old)
            box = Bnd_Box()
            BRepBndLib.Add_s(sh, box)
            lo, hi = box.CornerMin(), box.CornerMax()
            res["replaced"].append(i)
            res["now"][str(i)] = {"vol_cm3": abs(_props(sh)[0]) / 1e3, "bbox_mm": [lo.X(), lo.Y(), lo.Z(), hi.X(), hi.Y(), hi.Z()]}
        missing = [i for i in ids if i not in back]
        for i in missing:
            comp = label(paths[i][-1])
            changed.append(comp.Father())
            proto = referred(comp)
            st.RemoveComponent(comp)
            prune(proto)
            res["deleted"].append(i)
        if new:
            free = Sequence_TDF_Label()
            st.GetFreeShapes(free)
            top = free.Value(1)
            for nm, sh in new:
                proto = st.AddShape(_one([sh]), False)
                TDataStd_Name.Set_s(proto, TCollection_ExtendedString(nm or "new part"))
                st.AddComponent(top, proto, TopLoc_Location())
                res["inserted"].append(nm or "new part")
            changed.append(top)
        log(f"{len(res['replaced'])} parts reshaped, {same} as they were, {len(missing)} deleted, {len(new)} new")

    res = {"deleted": [], "moved": {}, "replaced": [], "inserted": [], "now": {}}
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
            t = _rigid(op["matrix"]) if op.get("matrix") else _trsf(op.get("translate"), op.get("rotate"))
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
        elif kind == "reshape":
            files = {int(i): f for i, f in (op.get("files") or {}).items()}
            reshape(sorted(files) or [int(i) for i in op.get("ids") or []], op.get("step"), files)
        elif kind == "insert":
            free = Sequence_TDF_Label()
            st.GetFreeShapes(free)
            top = free.Value(1)
            proto = st.AddShape(_shape_of(op["step"]), False)
            nm = str(op.get("name") or Path(op["step"]).stem)
            TDataStd_Name.Set_s(proto, TCollection_ExtendedString(nm))
            st.AddComponent(top, proto, TopLoc_Location(_trsf(op.get("translate"))))
            res["inserted"].append(nm)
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
    _write(doc, out)
    res["seconds"] = round(time.time() - t0, 1)
    log(f"written in {res['seconds']} s")
    return res


if __name__ == "__main__":
    a, run = sys.argv[1:], edit
    if a and a[0] == "--take":
        a, run = a[1:], take
    try:
        r = run(a[0], a[1], json.loads(Path(a[2]).read_text()), log=lambda s: print(s, flush=True))
        print("RESULT " + json.dumps(r), flush=True)
    except Exception as e:  # noqa: BLE001
        print("RESULT " + json.dumps({"error": f"{type(e).__name__}: {e}"}), flush=True)
