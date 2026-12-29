"""model-crafter's pieces without a browser: the axes grouped, the parts matched to SolidCraft's, its script, the validation, a robot
built by the own engine from a small STEP made here (two boxes and a shaft), its robot folder."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from model_crafter import export as ex
from model_crafter import solidcraft as sc
from model_crafter.step_parts import group_axes


def test_coaxial_bores_of_several_parts_are_one_axis():
    f = lambda part, r, pt, ax=(0, 1, 0), area=100.0, small=False: {"part": part, "face": part * 10, "axis": list(ax), "point": list(pt), "r": r,   # noqa: E731
                                                                       "area": area, "lo": -0.01, "hi": 0.01, "small": small}
    faces = [f(1, 14.0, (0.1, 0.0, 0.2), area=500), f(2, 8.5, (0.1, 0.05, 0.2000003)), f(3, 8.5, (0.1, -0.03, 0.2), ax=(0, -1, 0)),
             f(4, 8.5, (0.3, 0.0, 0.2)), f(5, 1.6, (0.1, 0.0, 0.5)), f(6, 3.0, (0.0, 0.0, 0.0), ax=(0, 0, 1), small=True)]
    ax = group_axes(faces, min_d_mm=4)
    assert len(ax) == 2 and ax[0]["parts"] == [1, 2, 3] and ax[0]["along"] == "+y" and ax[0]["diameters_mm"] == [17.0, 28.0]
    assert len(group_axes(faces, min_d_mm=0, small=True)) == 4


def test_parts_match_solidcraft_placements_by_name_volume_and_box():
    parts = [{"id": 0, "name": "MOTOR", "vol_cm3": 99.0, "bbox_mm": [0, 0, 0, 57, 69.5, 57]},       # our box: 12 mm loose on y
             {"id": 1, "name": "MOTOR", "vol_cm3": 99.0, "bbox_mm": [200, 0, 0, 257, 46, 57]},
             {"id": 2, "name": "PLATE", "vol_cm3": 10.0, "bbox_mm": [0, 0, -5, 100, 100, 0]}]
    body = lambda name, path, bb, vol: {"name": name, "path": path, "bbox": bb, "volume_mm3": vol}   # noqa: E731
    bodies = [body("MOTOR (2)", [1, 20], [200, 0, 0, 257, 46, 57], 99000.0), body("MOTOR", [1, 10], [0, 0, 0, 57, 46, 57], 99000.0),
              body("PLATE", [1, 30], [0, 0, -5, 100, 100, 0], 10000.0), body("SCREW", [1, 40], [5, 5, 0, 8, 8, 10], 50.0)]
    found, warn = sc.match(parts, bodies)
    assert not warn and found[0][0] == 10 and found[1][0] == 20 and found[2][0] == 30


def test_solidcraft_script_moves_parts_into_links_and_deletes_the_rest():
    spec = {"name": "arm", "links": [{"name": "base", "parts": [2], "material": "steel S355", "mass_kg": None, "parent": None, "joint": None},
                                     {"name": "l1", "parts": [0], "material": "x", "mass_kg": 0.5, "parent": "base",
                                      "joint": {"name": "j1", "type": "revolute", "axis": [0, 0, 1], "origin_mm": [0, 0, 10], "lower": -90, "upper": 90, "effort": 5, "velocity": 2}}]}
    imp = {"component": 1, "bodies": [{"name": "A", "path": [2, 10]}, {"name": "B", "path": [2, 30]}, {"name": "C", "path": [2, 40]}]}
    found = {0: (10, [2, 10], ["A"]), 2: (30, [2, 30], ["B"])}
    cmds, warn = sc.script(spec, imp, found, {"steel S355": 7850.0}, 0.1, Path("/tmp/x.urdf"), {"l1": 100.0})
    kinds = [c["command"] for c in cmds]
    assert kinds[0] == "component.unlock" and kinds[-1] == "file.export_urdf"
    moves = [c["params"] for c in cmds if c["command"] == "browser.reparent"]
    assert {"occurrences": [[2, 30]], "component": "L_base"} in moves and {"occurrences": [[2, 40]], "component": "L_not_used"} in moves
    mats = {c["params"]["name"]: c["params"]["density_g_cm3"] for c in cmds if c["command"] == "material.create"}
    assert mats == {"robot_base": 7.85, "robot_l1": 5.0}   # 0.5 kg over 100 cm³
    j = next(c["params"] for c in cmds if c["command"] == "joint.as_built")
    assert j["type"] == "revolute" and j["a"] == "L_base:1" and j["b"] == "L_l1:1" and j["limits"] == [[-90.0, 90.0]]


def _step(tmp: Path) -> Path:
    """A small STEP assembly: a base box, an arm box on it, a shaft between them (OpenCascade's XCAF writer)."""
    pytest.importorskip("OCP")
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    shapes = {"BASE": BRepPrimAPI_MakeBox(gp_Pnt(-50, -50, 0), 100, 100, 40).Shape(),
              "ARM": BRepPrimAPI_MakeBox(gp_Pnt(-15, -15, 60), 200, 30, 30).Shape(),
              "SHAFT": BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1)), 8, 40).Shape()}
    for name, s in shapes.items():
        lab = st.AddShape(s, False)
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(name))
    w = STEPCAFControl_Writer()
    w.Transfer(doc, STEPControl_AsIs)
    out = tmp / "arm.step"
    assert w.Write(str(out)) == IFSelect_RetDone
    return out


def test_own_engine_builds_and_validates_a_robot_folder(tmp_path):
    step = _step(tmp_path)
    from model_crafter.model import Model

    m = Model(step, tmp_path / "out")
    m.load(log=lambda s: None)
    names = {p["name"]: p["id"] for p in m.parts}
    assert {"BASE", "ARM", "SHAFT"} <= set(names), names
    m.spec = {"name": "arm", "origin_mm": [0, 0, 0], "links": [
        {"name": "base", "parts": [names["BASE"]], "material": "aluminium 6061-T6", "mass_kg": None, "parent": None, "joint": None},
        {"name": "arm", "parts": [names["ARM"], names["SHAFT"]], "material": "aluminium 6061-T6", "mass_kg": None, "parent": "base",
         "joint": {"name": "j1", "type": "revolute", "axis": [0, 0, 1], "origin_mm": [0, 0, 40], "lower": -170, "upper": 170, "effort": 20, "velocity": 3}}]}
    axes = m.axes(4)
    assert any(a["along"] == "+z" and abs(a["origin_mm"][0]) < 0.5 and abs(a["origin_mm"][1]) < 0.5 for a in axes)   # the shaft
    r = ex.export(m, "own", log=lambda s: None)
    assert r["engine"] == "own" and r["validation"]["ok"], r["validation"]["checks"]
    root = ET.parse(r["urdf"]).getroot()
    assert [j.get("name") for j in root.findall("joint")] == ["j1"]
    vol = (200 * 30 * 30 + np.pi * 8 ** 2 * 40) * 1e-9   # the arm and the shaft (m³)
    assert abs(r["validation"]["compiled_mass_kg"] - vol * 2700) < 0.02 * vol * 2700
    out = tmp_path / "out"
    assert (out / "project.yaml").is_file() and (out / "robot" / "arm.urdf").is_file()
    assert "joints: [j1]" in (out / "robot" / "arm.yaml").read_text()


def test_an_edited_files_parts_are_found_again_renumbered_renamed_or_split():
    from model_crafter.model import remap_parts

    refs = {10: {"name": "MOTOR", "vol_cm3": 100.0, "bbox_mm": [0, 0, 0, 50, 50, 50]},
            11: {"name": "MOTOR", "vol_cm3": 100.0, "bbox_mm": [200, 0, 0, 250, 50, 50]},
            12: {"name": "BRACKET", "vol_cm3": 20.0, "bbox_mm": [0, 0, 60, 80, 10, 70]},
            13: {"name": "HANDLE", "vol_cm3": 5.0, "bbox_mm": [0, 100, 0, 10, 110, 40]},      # deleted in the edit
            14: {"name": "SLIDER", "vol_cm3": 3.0, "bbox_mm": [300, 0, 0, 310, 30, 20]}}      # written as two solids
    parts = [{"id": 0, "name": "MOTOR", "vol_cm3": 100.0, "bbox_mm": [200, 0, 0, 250, 50, 50]},
             {"id": 1, "name": "MOTOR", "vol_cm3": 100.2, "bbox_mm": [0.3, 0, 0, 50.3, 50, 50]},
             {"id": 2, "name": "Part1", "vol_cm3": 20.0, "bbox_mm": [0, 0, 60, 80, 10, 70]},    # renamed by the writer
             {"id": 3, "name": "SOLID", "vol_cm3": 1.8, "bbox_mm": [300, 0, 0, 310, 18, 20]},
             {"id": 4, "name": "SOLID", "vol_cm3": 1.2, "bbox_mm": [300, 18, 0, 310, 30, 20]},
             {"id": 5, "name": "NEW", "vol_cm3": 9.0, "bbox_mm": [500, 0, 0, 520, 20, 20]}]
    moved, lost = remap_parts(refs, parts)
    assert moved == {10: [1], 11: [0], 12: [2], 14: [3, 4]} and lost == [13]


def _assembly_step(tmp: Path) -> Path:
    """A STEP assembly: TOP holds BASE and the sub-assembly LINK (ARMBOX, SHAFT)."""
    pytest.importorskip("OCP")
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    XCAFApp_Application.GetApplication_s().NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    named = lambda lab, n: (TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n)), lab)[1]   # noqa: E731
    top, link = named(st.NewShape(), "TOP"), named(st.NewShape(), "LINK")
    base = named(st.AddShape(BRepPrimAPI_MakeBox(gp_Pnt(-50, -50, 0), 100, 100, 40).Shape(), False), "BASE")
    arm = named(st.AddShape(BRepPrimAPI_MakeBox(gp_Pnt(-15, -15, 60), 200, 30, 30).Shape(), False), "ARMBOX")
    shaft = named(st.AddShape(BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1)), 8, 40).Shape(), False), "SHAFT")
    st.AddComponent(link, arm, TopLoc_Location())
    st.AddComponent(link, shaft, TopLoc_Location())
    st.AddComponent(top, base, TopLoc_Location())
    st.AddComponent(top, link, TopLoc_Location())
    st.UpdateAssemblies()
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.Transfer(doc, STEPControl_AsIs)
    out = tmp / "asm.step"
    assert w.Write(str(out)) == IFSelect_RetDone
    return out


def test_a_reshaped_part_stays_in_its_link_and_the_edit_is_told():
    """A part cut or grown in the editor: found by its name where that is certain, else reported lost; parts_diff tells all the parts."""
    from model_crafter.model import given_masses, parts_diff, remap_parts

    q = lambda i, n, v, bb: {"id": i, "name": n, "vol_cm3": v, "bbox_mm": bb}   # noqa: E731
    old = [q(0, "ARM", 180.0, [0, 0, 0, 200, 30, 30]), q(1, "SCREW", 1.0, [0, 0, 0, 5, 5, 40]), q(2, "SCREW", 1.0, [100, 0, 0, 105, 5, 40]),
           q(3, "SOLID", 50.0, [0, 0, 100, 50, 50, 150]), q(4, "SOLID", 9.0, [0, 80, 0, 20, 100, 20]), q(5, "BASE", 400.0, [0, 0, -40, 100, 100, 0])]
    new = [q(0, "BASE", 400.02, [0, 0, -40, 100, 100, 0]),            # as it was (the meshed volume a little off)
           q(1, "ARM", 90.0, [0, 0, 0, 100, 30, 30]),                 # cut in half
           q(2, "SCREW", 0.8, [0, 0, 0, 5, 5, 34]), q(3, "SCREW", 1.0, [100, 0, 0, 105, 5, 40]),   # one of two shortened
           q(4, "SOLID", 9.0, [0, 80, 0, 20, 100, 20]), q(5, "SOLID", 0.5, [10, 10, 110, 14, 14, 120]),   # 3 deleted, a small new one in its place
           q(6, "PIN", 2.0, [300, 0, 0, 305, 5, 5])]
    refs = {p["id"]: p for p in old}
    assert remap_parts(refs, new)[1] == [0, 3, 1]                      # (matching a config to its file stays strict)
    moved, lost = remap_parts(refs, new, reshaped=True)
    assert moved == {5: [0], 0: [1], 1: [2], 2: [3], 4: [4]} and lost == [3]
    d = parts_diff(old, new)
    assert [(c["name"], c["from_cm3"], c["to_cm3"]) for c in d["changed"]] == [("ARM", 180.0, 90.0), ("SCREW", 1.0, 0.8)]
    assert d["changed"][0]["moved_mm"] == 50.0 and d["gone"] == ["SOLID"] and d["added"] == ["SOLID", "PIN"] and d["same"] == 3
    spec = {"links": [{"name": "a", "parts": [1], "mass_kg": 2.0}, {"name": "b", "parts": [2]}, {"name": "c", "parts": [0], "mass_kg": 1.0}], "part_mass": {"2": {"kg": 1}}}
    assert given_masses(spec, [c["id"] for c in d["changed"]]) == ["a", "b"]


def test_chosen_parts_taken_out_and_put_back_reshaped(tmp_path):
    """take writes the chosen parts where they are, by name and id; reshape puts the changed ones back in their old placement (in a
    sub-assembly that was turned and moved), leaves the others alone, deletes a missing one and adds a new one."""
    from model_crafter import assembly_edit as ae
    from model_crafter.step_parts import scan_ocp, xcaf_leaves

    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location

    quiet = lambda s: None   # noqa: E731
    scan = lambda f, n: scan_ocp(f, tmp_path / n, log=quiet)["parts"]   # noqa: E731
    first = _assembly_step(tmp_path)
    ids = {p["name"]: p["id"] for p in scan(first, "s0")}
    turned = {"parts": {str(p["id"]): p["path"] for p in scan(first, "s0")},
              "ops": [{"op": "move", "ids": [ids["ARMBOX"], ids["SHAFT"]], "translate": [10, 20, 0], "rotate": {"axis": [0, 0, 1], "point": [0, 0, 0], "deg": 90}}]}
    src = tmp_path / "turned.step"
    ae.edit(str(first), str(src), turned, log=quiet)
    parts = scan(src, "s1")
    by = {p["name"]: p for p in parts}
    job = {"parts": {str(p["id"]): p["path"] for p in parts}, "ids": [by["ARMBOX"]["id"], by["SHAFT"]["id"], by["BASE"]["id"]]}
    got = tmp_path / "parts.step"
    assert ae.take(str(src), str(got), job, log=quiet)["parts"] == 3
    out = {p["name"]: p for p in scan(got, "s2")}
    assert set(out) == {f"{n}__p{by[n]['id']}" for n in by}
    assert all(abs(x - y) < 0.2 for n in by for x, y in zip(by[n]["bbox_mm"], out[f"{n}__p{by[n]['id']}"]["bbox_mm"]))   # where they are

    def edited(name, keep, extra=None, rename=False):   # what an editor would give back: the arm cut short, the kept parts, a new block
        _doc, st = ae._doc(str(got))
        new, to = ae._empty()
        top = to.NewShape()
        for nm, _g, sh, _c in xcaf_leaves(st):
            if nm.split("__")[0] not in keep:
                continue
            if nm.startswith("ARMBOX"):
                b = out[nm]["bbox_mm"]
                sh = BRepAlgoAPI_Cut(sh, BRepPrimAPI_MakeBox(gp_Pnt(b[0] - 1, b[4] - 50, b[2] - 1), gp_Pnt(b[3] + 1, b[4] + 1, b[5] + 1)).Shape()).Shape()
            lab = to.AddShape(ae._one([sh]), False)
            TDataStd_Name.Set_s(lab, TCollection_ExtendedString("Body" if rename else nm))
            to.AddComponent(top, lab, TopLoc_Location())
        if extra:
            lab = to.AddShape(BRepPrimAPI_MakeBox(gp_Pnt(*extra), 10, 10, 10).Shape(), False)
            TDataStd_Name.Set_s(lab, TCollection_ExtendedString("BLOCK"))
            to.AddComponent(top, lab, TopLoc_Location())
        to.UpdateAssemblies()
        ae._write(new, str(tmp_path / name))
        return str(tmp_path / name)

    res = ae.edit(str(src), str(tmp_path / "back.step"), {**job, "ops": [{"op": "reshape", "ids": job["ids"], "step": edited("e.step", {"ARMBOX", "BASE"}, (100, 100, 0))}]}, log=quiet)
    assert res["replaced"] == [by["ARMBOX"]["id"]] and res["deleted"] == [by["SHAFT"]["id"]] and res["inserted"] == ["BLOCK"]
    now = {p["name"]: p for p in scan(tmp_path / "back.step", "s3")}
    assert set(now) == {"ARMBOX", "BASE", "BLOCK"} and now["ARMBOX"]["group"] == by["ARMBOX"]["group"]
    assert abs(now["ARMBOX"]["vol_cm3"] - (180 - 45)) < 0.01                    # 50 of its 200 mm off
    was = by["ARMBOX"]["bbox_mm"]
    assert all(abs(x - y) < 0.2 for x, y in zip(now["ARMBOX"]["bbox_mm"], [*was[:4], was[4] - 50, was[5]]))
    assert all(abs(x - y) < 0.2 for x, y in zip(now["ARMBOX"]["bbox_mm"], res["now"][str(by["ARMBOX"]["id"])]["bbox_mm"]))
    assert abs(now["BLOCK"]["bbox_mm"][0] - 100) < 0.2 and abs(now["BASE"]["vol_cm3"] - 400) < 1e-3
    with pytest.raises(RuntimeError, match="keep the components' names"):      # every name lost: refused, not taken as all deleted
        ae.edit(str(src), str(tmp_path / "no.step"), {**job, "ops": [{"op": "reshape", "ids": job["ids"], "step": edited("r.step", {"BASE"}, None, True)}]}, log=quiet)
    with pytest.raises(RuntimeError, match="no placement"):
        ae.take(str(src), str(got), {**job, "ids": [99]}, log=quiet)


def test_a_split_parts_given_mass_is_shared_not_repeated(tmp_path):
    import json

    from model_crafter.model import Model

    step = tmp_path / "arm.step"
    step.write_text("x")
    part = lambda i, n, v, bb: {"id": i, "name": n, "group": "", "kind": "part", "vol_cm3": v, "bbox_mm": bb}   # noqa: E731
    m = Model(step, tmp_path / "out")
    m.parts = [part(0, "SOLID", 3.0, [0, 0, 0, 30, 10, 10]), part(1, "SOLID", 1.0, [30, 0, 0, 40, 10, 10]), part(2, "PLATE", 5.0, [90, 0, 0, 100, 50, 10])]
    (tmp_path / "out").mkdir()
    m.spec_file.write_text(json.dumps({"name": "r", "links": [{"name": "b", "parts": [7, 8]}], "source": {"file": "old.step", "stamp": "else"},
        "refs": {"7": part(7, "MOTOR", 4.0, [0, 0, 0, 40, 10, 10]), "8": part(8, "PLATE", 5.0, [90, 0, 0, 100, 50, 10])},
        "part_mass": {"7": {"kg": 0.4, "est": True}, "8": {"kg": 0.1}}}))
    m.load_spec()
    pm = m.spec["part_mass"]
    assert m.spec["links"][0]["parts"] == [0, 1, 2] and pm["0"]["est"] and [round(pm[k]["kg"], 9) for k in "012"] == [0.3, 0.1, 0.1]


def test_an_edit_from_the_editor_opens_as_a_version_and_a_bad_one_leaves_the_file_open(tmp_path):
    import json
    import time

    pytest.importorskip("viser")
    from model_crafter import assembly_edit as ae
    from model_crafter.app import serve

    step = _assembly_step(tmp_path)
    c = serve(step, tmp_path / "out", port=0)

    def ready(name):
        for _ in range(300):
            if c.loaded and c.model.step.name == name:
                return
            time.sleep(0.1)
        raise AssertionError(c.status)

    ready("asm.step")
    ids = {p["name"]: p["id"] for p in c.model.parts}
    c.model.spec["links"] = [{**c.model.spec["links"][0], "name": "base", "parts": [ids["BASE"]]}]
    c.model.save_spec()
    before = c.model.spec_file.read_text()
    edited = tmp_path / "out" / "asm.step.part"
    ae.edit(str(step), str(tmp_path / "e.step"), {"parts": {str(p["id"]): p["path"] for p in c.model.parts}, "ops": [{"op": "delete", "ids": [ids["SHAFT"]]}]}, log=lambda s: None)
    (tmp_path / "e.step").replace(edited)
    c._take_edited(edited)
    ready("asm.e1.step")
    for _ in range(100):   # (what changed is worked out just after the file counts as loaded)
        if c.diff:
            break
        time.sleep(0.05)
    assert c.diff["gone"] == ["SHAFT"] and c.diff["changed"] == [] and c.diff["same"] == 2 and c.model.remap_report["kept"] == 1
    assert [e["summary"] for e in c._history()] == ["edited in SolidCraft"] and json.loads(before)["links"] == json.loads((tmp_path / "out/steps/asm.e1.before.robot.json").read_text())["links"]
    now = c.model.spec_file.read_text()
    edited.write_text("not a STEP")
    c.loaded = True
    c._take_edited(edited)
    for _ in range(300):
        if c.loaded and "stays open" in c.status:
            break
        time.sleep(0.1)
    assert "stays open" in c.status
    assert c.loaded and c.model.step.name == "asm.e1.step" and len(c._history()) == 1 and c.model.spec_file.read_text() == now


def test_assembly_edits_delete_and_move_on_the_step_itself(tmp_path):
    from model_crafter import assembly_edit as ae
    from model_crafter.step_parts import scan_ocp

    step = _assembly_step(tmp_path)
    info = scan_ocp(step, tmp_path / "scan", log=lambda s: None)
    ids = {p["name"]: p["id"] for p in info["parts"]}
    assert set(ids) == {"BASE", "ARMBOX", "SHAFT"} and all(len(p["path"]) >= 2 for p in info["parts"])
    job = {"parts": {str(p["id"]): p["path"] for p in info["parts"]},
           "ops": [{"op": "delete", "ids": [ids["SHAFT"]]}, {"op": "move", "ids": [ids["ARMBOX"]], "translate": [10, 0, 0]}]}
    res = ae.edit(str(step), str(tmp_path / "edited.step"), job, log=lambda s: None)
    assert res["deleted"] == [ids["SHAFT"]] and list(res["moved"]) == [str(ids["ARMBOX"])]
    again = {p["name"]: p for p in scan_ocp(tmp_path / "edited.step", tmp_path / "scan2", log=lambda s: None)["parts"]}
    assert set(again) == {"BASE", "ARMBOX"}                                   # the shaft gone, no loose copy of it left
    assert abs(again["ARMBOX"]["bbox_mm"][0] - (-15 + 10)) < 0.2              # moved 10 mm along x
    assert abs(again["BASE"]["bbox_mm"][0] - (-50)) < 0.2                     # the base where it was
    # a whole sub-assembly moved and nothing else: written where it was put (OpenCascade does not see that change by itself)
    job["ops"] = [{"op": "move", "ids": [ids["ARMBOX"], ids["SHAFT"]], "translate": [-20, 0, 0], "rotate": {"axis": [0, 0, 1], "point": [0, 0, 0], "deg": 180}}]
    res = ae.edit(str(step), str(tmp_path / "sub.step"), job, log=lambda s: None)
    again = {p["name"]: p for p in scan_ocp(tmp_path / "sub.step", tmp_path / "scan3", log=lambda s: None)["parts"]}
    assert set(again) == {"BASE", "ARMBOX", "SHAFT"} and set(res["moved"]) == {str(ids["ARMBOX"]), str(ids["SHAFT"])}
    assert abs(again["ARMBOX"]["bbox_mm"][0] - (-205)) < 0.2 and abs(again["SHAFT"]["bbox_mm"][0] - (-28)) < 0.2
    assert again["ARMBOX"]["group"] == "TOP / LINK" and abs(again["BASE"]["bbox_mm"][0] - (-50)) < 0.2
    # a part inside a sub-assembly placed twice is the same part in both: refused, not moved in the other copy as well
    twice = {"parts": {**job["parts"], "90": [job["parts"][str(ids["BASE"])][0], "0:1:1:1:9", *job["parts"][str(ids["ARMBOX"])][2:]]},
             "ops": [{"op": "move", "ids": [ids["ARMBOX"]], "translate": [1, 0, 0]}]}
    with pytest.raises(RuntimeError, match="placed 2 times"):
        ae.edit(str(step), str(tmp_path / "no.step"), twice, log=lambda s: None)


def test_joint_sim_motion_and_loads():
    """The light simulator: a revolute joint and a slider on it reach their targets in their limits, the chain's poses follow,
    and the gravity loads are those worked out by hand."""
    import numpy as np

    from model_crafter.sim import JointSim

    spec = {"links": [{"name": "base", "parts": [], "parent": None},
                      {"name": "l1", "parts": [], "parent": "base", "joint": {"name": "j1", "type": "revolute", "axis": [0, 1, 0], "origin_mm": [0, 0, 0],
                                                                                 "lower": -90, "upper": 90, "effort": 5, "velocity": 2}},
                      {"name": "l2", "parts": [], "parent": "l1", "joint": {"name": "j2", "type": "prismatic", "axis": [1, 0, 0], "origin_mm": [100, 0, 0],
                                                                               "lower": 0, "upper": 50, "effort": 20, "velocity": 0.1}}]}
    s = JointSim(spec, {"base": (1, [0, 0, 0]), "l1": (1, [0.1, 0, 0]), "l2": (0.5, [0.2, 0, 0])})
    s.loads(s.poses())
    assert abs(s.joints[0]["load"] + 1.962) < 1e-3 and abs(s.joints[1]["load"]) < 1e-9   # level: 1 kg at 0.1 m + 0.5 kg at 0.2 m
    s.command({"j1": 120, "j2": 50})   # (120 is past the limit: held at 90)
    for _ in range(500):
        if not s.step(0.02):
            break
    st = {j["name"]: j for j in s.state()["joints"]}
    assert st["j1"]["q"] == 90.0 and st["j2"]["q"] == 50.0
    T = s.poses()
    assert np.allclose(T["l2"][:3, :3] @ [0.2, 0, 0] + T["l2"][:3, 3], [0, 0, -0.25], atol=1e-6)
    s.loads(T)
    assert abs(s.joints[0]["load"]) < 1e-6 and abs(abs(s.joints[1]["load"]) - 4.905) < 1e-3
    s.sweep()
    for _ in range(5000):
        if not s.step(0.02):
            break
    assert s.mode == "idle" and all(j["q"] == 0 for j in s.state()["joints"])


def test_colour_meshes_and_urdf_materials(tmp_path):
    """A link's triangles grouped by colour (a part's, and a face's own from the STEP); the URDF gets a visual and a material a
    colour."""
    import xml.etree.ElementTree as ET

    import numpy as np

    from model_crafter import urdf_builder as ub

    v = np.array([[0, 0, 0], [0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.01]], np.float32)
    f = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]], np.int32)
    meshes = {"v0": v, "f0": f, "s0": np.array([0, 1, 2, 3], np.int32), "v1": v + 0.05, "f1": f, "s1": np.zeros(4, np.int32)}

    class Z(dict):
        files = property(lambda self: list(self.keys()))

    z = Z(meshes)
    colors = {0: {"hex": "#a0a0a0", "faces": {1: "#ff0000"}}, 1: {"hex": "#00ff00", "faces": {}}}
    groups = ub.colour_meshes([0, 1], z, colors)
    assert {g[0]: len(g[2]) for g in groups} == {"#a0a0a0": 3, "#00ff00": 4, "#ff0000": 1}
    spec = {"name": "t", "links": [{"name": "base", "parts": [0, 1], "parent": None}]}
    res = ub.build(spec, z, [{"id": 0, "name": "a"}, {"id": 1, "name": "b"}], tmp_path, {}, colors=colors, visual_max_tris=0)
    root = ET.parse(res["urdf"]).getroot()
    rgba = sorted(c.get("rgba") for c in root.iter("color"))
    assert len(root.findall("link/visual")) == 3 and rgba == ["0 1 0 1", "0.6275 0.6275 0.6275 1", "1 0 0 1"]


def test_studio_folder_guard(tmp_path, monkeypatch):
    """Export to Studio writes only into a new folder or one model-crafter wrote before."""
    from model_crafter import export as ex

    monkeypatch.setenv("STUDIO_EXAMPLES", str(tmp_path))
    assert ex.studio_folder_state("arm_crafted")["ok"]
    (tmp_path / "theirs").mkdir()
    assert not ex.studio_folder_state("theirs")["ok"]
    (tmp_path / "ours").mkdir()
    (tmp_path / "ours" / ex.STUDIO_MARK).write_text("{}")
    st = ex.studio_folder_state("ours")
    assert st["ok"] and st["exists"] and st["ours"]
    assert not ex.studio_folder_state("../x/..")["ok"] or ex.studio_folder_state("../x/..")["path"].startswith(str(tmp_path))


def test_studio_workspace_and_what_is_kept(tmp_path, monkeypatch):
    """The workspace can be another folder than the default; writing a project again replaces its robot and leaves other files."""
    import json
    from types import SimpleNamespace

    from model_crafter import export as ex

    a, b = tmp_path / "a", tmp_path / "b"
    (a / "theirs").mkdir(parents=True)
    (a / "theirs/project.yaml").write_text("")
    b.mkdir()
    monkeypatch.setenv("STUDIO_EXAMPLES", str(a))
    assert ex.studio_workspaces()[0] == a.resolve() and ex.studio_projects(a) == [{"name": "theirs", "ours": False}]
    assert ex.studio_folder_state("theirs", str(b))["path"] == str(b.resolve() / "theirs")
    assert "no such folder" in ex.studio_folder_state("x", str(tmp_path / "none"))["why"]
    assert "no such folder" in ex.studio_folder_state("x", "b")["why"]   # (a relative path: from where?)
    robot = tmp_path / "robot"
    robot.mkdir()
    (robot / "old.urdf").write_text("1")
    m = SimpleNamespace(step=tmp_path / "a.step", spec_file=tmp_path / "none.json")
    r = ex.studio_export(m, robot, "arm", "arm", workspace=str(b))
    assert not r["replaced"] and (b / "arm/robot/old.urdf").is_file() and not (a / "arm").exists()
    (b / "arm/README.md").write_text("mine")
    (robot / "old.urdf").rename(robot / "new.urdf")
    assert ex.studio_export(m, robot, "arm", "arm", workspace=str(b))["replaced"]
    assert (b / "arm/README.md").read_text() == "mine" and [f.name for f in (b / "arm/robot").iterdir()] == ["new.urdf"]
    assert ex.studio_projects(b) == [{"name": "arm", "ours": True}]
    # the STEP by a relative path when it is in the studio's folder, and only its name with the robot's definition
    m.step, m.spec_file = tmp_path / "cad/a.step", tmp_path / "robot.json"
    m.spec_file.write_text(json.dumps({"source": {"file": str(m.step), "stamp": "x"}}))
    ex.studio_export(m, robot, "arm", "arm", workspace=str(b))
    assert "  file: ../../cad/a.step\n" in (b / "arm/project.yaml").read_text()
    assert json.loads((b / "arm/cad_robot.json").read_text())["source"] == {"file": "a.step", "stamp": "x"}


def test_drive_gains_and_configs(tmp_path):
    """The studio config's drives: implicit gains as before; an explicit drive's capped by the joint's inertia (robotnode's rule:
    kd dt / J <= 0.5, 0.2 with the MIT drive's delay; kp <= kd^2 / 4J); an MIT drive's in its frame; Isaac Sim refuses MIT."""
    import pytest
    import yaml

    from model_crafter import export as ex

    joints = [("j1", "revolute", 10.0), ("j2", "revolute", 10.0)]
    J = {"j1": 0.1, "j2": 0.0006}
    kp, kd, _ = ex.drive_gains(joints, J, "position", 0.001)
    assert kp[0] == kp[1] and abs(kd[0] - 0.06 * kp[0]) < 1e-3
    kp, kd, notes = ex.drive_gains(joints, J, "mit", 0.001)
    assert kd[0] <= 5.0 and kd[1] * 0.001 / J["j2"] <= 0.2 + 1e-9 and kp[1] <= kd[1] ** 2 / (4 * J["j2"]) + 1e-6 and notes
    txt = ex.actuator_text("arm", joints, {"j1": 3.0, "j2": 3.0}, kp, kd, "mit", "mit", notes)
    a = yaml.safe_load(txt)
    assert a["kind"] == "mit" and a["command"] == "mit" and a["mit_ranges"]["kd"] == 5.0
    cfg = yaml.safe_load(ex.config_text("arm", "arm.urdf", joints, "tip", "mujoco", "arm_actuator.yaml", kp, kd, "mit", "mit"))
    assert cfg["runner"]["actuator"] == "arm_actuator.yaml" and cfg["runner"]["dt"] == 0.001 and "kp" not in cfg["controller"]
    with pytest.raises(ValueError):
        ex.check_drive("isaac", "mit", "position")


def test_frames_merge_and_tip_keep_the_dynamics(tmp_path):
    """SolidCraft-style URDF (tilted frames, a link a part): folded, reframed, a tcp added; masses, inertia and gravity the same."""
    pin = pytest.importorskip("pinocchio")
    import xml.etree.ElementTree as ET

    import numpy as np
    import trimesh

    from model_crafter import frames

    trimesh.creation.box((0.02, 0.03, 0.05)).export(tmp_path / "box.stl")

    def link(n, m, c):
        return (f'<link name="{n}"><inertial><origin xyz="{c}" rpy="0.3 0.1 0"/><mass value="{m}"/>'
                f'<inertia ixx="1e-4" ixy="1e-6" ixz="0" iyy="2e-4" iyz="0" izz="3e-4"/></inertial>'
                f'<visual><origin xyz="0 0 0.01" rpy="0 0.2 0"/><geometry><mesh filename="box.stl"/></geometry>'
                f'<material name="g"><color rgba="0.5 0.5 0.5 1"/></material></visual>'
                f'<collision><geometry><mesh filename="box.stl"/></geometry></collision></link>')

    xml = ('<robot name="t"><link name="world_root"/>' + link("L_base", 1.0, "0 0 0.02") + link("L_a", 0.6, "0.05 0 0")
           + link("part_a", 0.3, "0 0.02 0") + link("L_b", 0.4, "0 0 0.04") + link("part_b", 0.2, "0.01 0 0")
           + '<joint name="root" type="fixed"><parent link="world_root"/><child link="L_base"/></joint>'
           + '<joint name="j1" type="revolute"><parent link="L_base"/><child link="L_a"/><origin xyz="0 0 0.1" rpy="0 1.5707963 0.4"/>'
             '<axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="5" velocity="2"/></joint>'
           + '<joint name="fa" type="fixed"><parent link="L_a"/><child link="part_a"/><origin xyz="0.02 0 0" rpy="0.5 0 0"/></joint>'
           + '<joint name="j2" type="revolute"><parent link="part_a"/><child link="L_b"/><origin xyz="0 0.1 0" rpy="-0.7 0 0.2"/>'
             '<axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="5" velocity="2"/></joint>'
           + '<joint name="fb" type="fixed"><parent link="L_b"/><child link="part_b"/><origin xyz="0 0 0.03" rpy="0 0 1"/></joint></robot>')
    u = tmp_path / "t.urdf"
    u.write_text(xml)

    def dyn(path, rot=np.eye(3)):
        m = pin.buildModelFromUrdf(str(path))
        d = m.createData()
        out = []
        for q in (np.zeros(2), np.array([0.4, -0.9])):
            pin.forwardKinematics(m, d, q)
            out.append((pin.crba(m, d, q).copy(), pin.computeGeneralizedGravity(m, d, q).copy(),
                        rot @ pin.centerOfMass(m, d, q), [rot @ d.oMi[i].translation for i in range(1, m.njoints)]))
        return out

    before = dyn(u)
    r = frames.merge_fixed(u, {"L_base", "L_a", "L_b"}, "L_base", "parts")
    assert r["links"] == 3 and r["hulls"] == 1
    spec = {"origin_mm": [0, 0, 0], "links": [
        {"name": "base", "parent": None, "joint": None, "frame": {"z": "+z", "x": "-x"}},
        {"name": "a", "parent": "base", "joint": {"axis": [1, 0, 0], "origin_mm": [0, 0, 100]}, "frame": None},
        {"name": "b", "parent": "a", "joint": {"axis": [0, 1, 0], "origin_mm": [0, 0, 0]}, "frame": {"z": "joint", "x": "+x"}}],
        "tip": {"link": None, "point_mm": [0, 0, 300], "frame": {"z": "-z"}}}
    names = {"base": "L_base", "a": "L_a", "b": "L_b"}
    assert frames.reframe(u, spec, names) == "tcp"
    frames.simplify_visuals(u, "coarse")
    after = dyn(u, rot=np.diag([-1.0, -1.0, 1.0]))   # (the base frame turned 180° about z: back to the old axes)
    for (M0, g0, c0, p0), (M1, g1, c1, p1) in zip(before, after):
        assert np.allclose(M0, M1, atol=1e-9) and np.allclose(g0, g1, atol=1e-8) and np.allclose(c0, c1, atol=1e-9)
        assert np.allclose(p0, p1, atol=1e-9)
    root = ET.parse(u).getroot()
    assert {L.get("name") for L in root.findall("link")} == {"L_base", "L_a", "L_b", "tcp"}
    for j in root.findall("joint"):   # L_a with no frame: the base's (the robot's), so no turn from it
        if j.get("name") == "j1":
            assert j.find("origin").get("rpy") == "0 0 0"
    assert frames.frame_matrix({"z": "joint", "x": "+x"}, {"axis": [0, 1, 0]})[:, 2].tolist() == [0, 1, 0]
    with pytest.raises(ValueError):
        frames.frame_matrix({"z": "+x", "x": "-x"})


def test_exact_mass_from_the_solid():
    """A 20 x 30 x 50 mm box moved to (100, 0, 0): volume, centre and inertia as the formulas give; the engine takes them over the mesh's."""
    pytest.importorskip("OCP")
    import numpy as np
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt

    from model_crafter import urdf_builder as ub
    from model_crafter.step_mass import props

    a, b, c = 20.0, 30.0, 50.0
    p = props(BRepPrimAPI_MakeBox(gp_Pnt(100, 0, 0), a, b, c).Shape())
    V = a * b * c
    assert abs(p["vol_mm3"] - V) < 1e-6 * V
    assert np.allclose(p["com_mm"], [110, 15, 25])
    assert np.allclose(np.diag(p["I_mm5"]), [V * (b * b + c * c) / 12, V * (a * a + c * c) / 12, V * (a * a + b * b) / 12], rtol=1e-9)
    # the engine: the exact numbers win over a mesh that is wrong on purpose (a box twice as big)
    import trimesh

    big = trimesh.creation.box((0.04, 0.06, 0.1))
    ex = (p["vol_mm3"] * 1e-9, np.asarray(p["com_mm"]) * 1e-3, np.asarray(p["I_mm5"]) * 1e-15)
    m, com, I, warn, _, _ = ub.inertial([(big.vertices, big.faces)], 2700.0, None, [ex])
    assert abs(m - V * 1e-9 * 2700) < 1e-9 and np.allclose(com, [0.11, 0.015, 0.025])
    m2, *_ = ub.inertial([(big.vertices, big.faces)], 2700.0, None, None)
    assert abs(m2 - 8 * m) < 1e-6


def test_part_masses_printed_fill_and_datasheet():
    """Printed parts at a fill, a bought part at its datasheet mass (spread over its shape), the rest at the link's material."""
    import numpy as np
    import trimesh

    from model_crafter import urdf_builder as ub
    from model_crafter.model import clean_part_mass, part_category, part_mass_model

    assert part_category({"group": "arm / Link1 / Link1_3D_Printed_Parts"}) == "printed"
    assert part_category({"group": "arm / Link1 / Link1_Purchase_Parts"}) == "bought"
    assert part_category({"group": "arm / Link1 / Link1_Metal_Parts"}) == "machined"
    assert part_category({"group": "arm"}) is None
    pm = clean_part_mass({"1": {"material": "PLA (printed, along layers)", "fill": 0.5}, "2": {"kg": 0.3, "material": "x"},
                          "3": {"material": "no such"}, "9": {"kg": 1}}, {1, 2, 3})
    assert pm == {"1": {"material": "PLA (printed, along layers)", "fill": 0.5}, "2": {"kg": 0.3}}
    spec = {"part_mass": pm}
    dens, kgs = part_mass_model(spec)({"material": "aluminium 6061-T6"}, [1, 2, 3])
    assert dens == [1240.0 * 0.5, 2700.0, 2700.0] and kgs == [None, 0.3, None]
    box = trimesh.creation.box((0.01, 0.01, 0.01))   # 1 cm³ each
    parts = [(box.vertices + [k * 0.1, 0, 0], box.faces) for k in range(3)]
    m, com, I, *_ = ub.inertial(parts, dens, None, None, kgs)
    assert abs(m - (0.62e-3 + 0.3 + 2.7e-3)) < 1e-9
    m1, _, I1, *_ = ub.inertial(parts[1:2], 2700.0, None, None, [0.3])   # the bought part alone: its inertia scaled to its mass
    assert abs(m1 - 0.3) < 1e-12 and np.allclose(I1, 0.3 * (0.01 ** 2 + 0.01 ** 2) / 12 * np.eye(3))


def test_review_finds_facing_masses_and_reference_senses(tmp_path):
    """The reBot's mistakes made small: a robot reaching along CAD -x, printed and bought parts weighed as solid aluminium, a joint
    turning the other way from a reference URDF (and the reference itself turned 180°)."""
    from model_crafter import review

    class M:
        parts = [{"id": 1, "name": "plate", "group": "arm / Link1_3D_Printed_Parts", "kind": "structural", "vol_cm3": 10.0},
                 {"id": 2, "name": "DM-J4310", "group": "arm / Link1_Purchase_Parts", "kind": "motors", "vol_cm3": 99.0},
                 {"id": 3, "name": "screw", "group": "arm", "kind": "small", "vol_cm3": 0.1}]

        def part(self, i):
            return next((p for p in self.parts if p["id"] == i), None)

    spec = {"name": "r", "origin_mm": [0, 0, 0], "links": [
        {"name": "base", "parts": [1], "material": "aluminium 6061-T6", "parent": None, "joint": None},
        {"name": "arm", "parts": [2], "material": "aluminium 6061-T6", "parent": "base",
         "joint": {"name": "j1", "type": "revolute", "axis": [0, 1, 0], "origin_mm": [-200, 0, 100], "lower": -180, "upper": 180, "effort": 10, "velocity": 3}}],
        "tip": {"link": None, "point_mm": None, "frame": None}}
    fs = review.review_spec(M(), spec, None, [])
    titles = " | ".join(f["title"] for f in fs)
    assert "faces CAD -x" in titles and "printed parts weighed as solid" in titles and "bought parts weighed from their solid" in titles
    assert "on no bore" in titles and "screws and nuts left out" in titles and "default limits" in titles
    fr = next(f for f in fs if "faces CAD" in f["title"])
    assert fr["fix"]["frame"] == {"z": "+z", "x": "-x"}
    spec["links"][0]["frame"] = fr["fix"]["frame"]   # turned: no longer reported
    assert not any("faces CAD" in f["title"] for f in review.review_spec(M(), spec, None, []))

    def urdf(path, axis2, flip_base):
        rpy = "0 0 3.14159265" if flip_base else "0 0 0"
        path.write_text(f"""<robot name="t"><link name="b"/>
<link name="a"><inertial><mass value="1"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="c"><inertial><origin xyz="0.1 0 0"/><mass value="0.5"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<joint name="j1" type="revolute"><parent link="b"/><child link="a"/><origin xyz="0 0 0.1" rpy="{rpy}"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="5" velocity="2"/></joint>
<joint name="j2" type="revolute"><parent link="a"/><child link="c"/><origin xyz="0.2 0 0"/><axis xyz="{axis2}"/><limit lower="-3" upper="3" effort="5" velocity="2"/></joint></robot>""")
        return path

    ours = urdf(tmp_path / "ours.urdf", "0 1 0", False)
    ref = urdf(tmp_path / "ref.urdf", "0 1 0", True)   # the same robot, built facing the other way: j2's axis turned with it
    c = review.compare(ours, ref)
    assert abs(abs(c["yaw_deg"]) - 180) < 1e-6 and [r["sense"] for r in c["rows"]] == ["same", "same"]
    ref2 = urdf(tmp_path / "ref2.urdf", "0 -1 0", True)   # and with j2 turning the other way
    c2 = review.compare(ours, ref2)
    assert [r["sense"] for r in c2["rows"]] == ["same", "opposite"]
    assert any("j2 turns the other way" in f["title"] for f in c2["findings"])


def test_reference_agree_and_build_options(tmp_path):
    """The definition against a reference URDF (no URDF built): a joint turning the other way and the robot facing the other way are
    found and made to agree (limits and drives taken over); the builder's options are kept clean in the spec."""
    from model_crafter.model import clean_build, clean_reference
    from model_crafter.review import compare_spec, make_agree

    ref = tmp_path / "ref.urdf"
    ref.write_text("""<robot name="t"><link name="b"><inertial><mass value="2"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="a"><inertial><mass value="1"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="c"><inertial><origin xyz="-0.1 0 0"/><mass value="0.5"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<joint name="r1" type="revolute"><parent link="b"/><child link="a"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="20" velocity="5"/></joint>
<joint name="r2" type="revolute"><parent link="a"/><child link="c"/><origin xyz="0.2 0 0"/><axis xyz="0 1 0"/><limit lower="-1" upper="0.5" effort="7" velocity="9"/></joint></robot>""")
    # ours: the same arm built along CAD -x, its second joint about -y (CAD), so in its own frame it turns the other way
    spec = {"origin_mm": [0, 0, 0], "links": [
        {"name": "base", "parts": [], "parent": None, "joint": None, "frame": None},
        {"name": "l1", "parts": [], "parent": "base", "joint": {"name": "j1", "type": "revolute", "axis": [0, 0, 1], "origin_mm": [0, 0, 100], "lower": -180, "upper": 180, "effort": 10, "velocity": 3}},
        {"name": "l2", "parts": [], "parent": "l1", "joint": {"name": "j2", "type": "revolute", "axis": [0, 1, 0], "origin_mm": [-200, 0, 100], "lower": -180, "upper": 180, "effort": 10, "velocity": 3}}],
        "tip": {}}
    lm = {"base": (2.0, 0), "l1": (1.0, 0), "l2": (0.5, 0)}
    c = compare_spec(spec, lm, ref)
    assert abs(abs(c["yaw_deg"]) - 180) < 1e-6 and [r["sense"] for r in c["rows"]] == ["same", "opposite"] and not c["agree"]
    sp, done = make_agree(spec, lm, ref, ["senses", "facing", "limits"])
    c2 = compare_spec(sp, lm, ref)
    assert abs(c2["yaw_deg"]) < 1e-6 and [r["sense"] for r in c2["rows"]] == ["same", "same"] and c2["agree"], c2["findings"]
    j2 = sp["links"][2]["joint"]
    assert j2["axis"] == [-0.0, -1.0, -0.0] and j2["effort"] == 7 and abs(j2["lower"] + 57.2958) < 0.01 and abs(j2["upper"] - 28.6479) < 0.01
    assert clean_build({"engine": "own", "detail": "coarse", "runner": "isaac", "colors": False, "chord": 0.2, "studio": " x ", "bogus": 1, "actuator": "nope"}) == \
        {"engine": "own", "detail": "coarse", "runner": "isaac", "colors": False, "chord": 0.2, "studio": "x"}
    assert clean_reference("  ~/a.urdf ") == "~/a.urdf" and clean_reference("") is None


def test_motor_library_and_urdf_agreement(tmp_path, monkeypatch):
    """A part's name finds its motor in robot-studio's actuator library (armature = rotor inertia x ratio²), and agreement() reads a URDF
    against itself as agreeing, number by number, and against a changed one as not (an axis turned the other way, a mass)."""
    from pathlib import Path

    from model_crafter import motors
    from model_crafter.review import agreement

    lib = Path("/mnt/disk-1/dev/robot_studio-commands/robotnode/src/robotnode/actuator_library.py")
    if lib.is_file():
        monkeypatch.setenv("ROBOTNODE_LIBRARY", str(lib))
        motors._LIB = None
        assert motors.match("DM-J4340P") == "damiao_dm_j4340p_2ec_24v" and motors.match("DM-J4310") == "damiao_dm_j4310_2ec"
        assert motors.match("6803ZZ") is None
        p = motors.preset("damiao_dm_j4310_2ec")
        assert abs(p["armature"] - 1.8e-5 * 10 ** 2) < 1e-9 and p["peak_torque"] == 7
        dv = motors.drive_values({"links": [{"joint": {"name": "j1", "motor": "damiao_dm_j4310_2ec"}}, {"joint": {"name": "j2"}}]}, ["j1", "j2"])
        assert dv["armature"] == [p["armature"], 0.0]

    def urdf(path, axis2="0 1 0", m2=0.5):
        path.write_text(f"""<robot name="t"><link name="b"><inertial><mass value="2"/><inertia ixx="1e-3" iyy="2e-3" izz="3e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="a"><inertial><origin xyz="0 0 0.05"/><mass value="1"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="c"><inertial><origin xyz="0.1 0 0"/><mass value="{m2}"/><inertia ixx="1e-3" iyy="2e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>
<joint name="j1" type="revolute"><parent link="b"/><child link="a"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="20" velocity="5"/></joint>
<joint name="j2" type="revolute"><parent link="a"/><child link="c"/><origin xyz="0.2 0 0" rpy="0.3 0 0"/><axis xyz="{axis2}"/><limit lower="-1" upper="1" effort="7" velocity="9"/></joint></robot>""")
        return path

    a = urdf(tmp_path / "a.urdf")
    r = agreement(a, a)
    assert r["agree"] and all(x["origin_apart_mm"] == 0 and x["inertia_diff_pct"] == 0 for x in r["rows"]) and r["rows"][1]["length_mm"] == [200.0, 200.0]
    r2 = agreement(urdf(tmp_path / "b.urdf", "0 -1 0", 0.8), a)
    assert not r2["agree"] and r2["rows"][1]["sense"] == "opposite" and r2["rows"][1]["mass"] == [0.8, 0.5]


def _toy(tmp_path):
    """A two-finger toy: a reference URDF with its meshes, and the same robot as a STEP's parts, drawn turned 180 degrees and shifted."""
    import numpy as np
    import trimesh

    B = trimesh.creation.box
    at = lambda m, *t: (m.apply_translation(t), m)[1]   # noqa: E731
    # in the reference's world at q = 0: base, arm (joint 0.1 up), palm (fixed), two fingers
    world = {"base": [at(B([0.2, 0.1, 0.1]), 0.02, 0, 0.05)], "arm": [at(B([0.3, 0.04, 0.05]), 0.2, 0, 0.13), at(B([0.05, 0.07, 0.02]), 0.3, 0.01, 0.17)],
             "palm": [at(B([0.03, 0.12, 0.05]), 0.37, 0, 0.13)], "left": [at(B([0.06, 0.02, 0.03]), 0.42, 0.02, 0.13)], "right": [at(B([0.06, 0.02, 0.04]), 0.42, -0.02, 0.13)]}
    origin = {"base": [0, 0, 0], "arm": [0, 0, 0.1], "palm": [0.35, 0, 0.13], "left": [0.35, 0, 0.13], "right": [0.35, 0, 0.13]}
    (tmp_path / "m").mkdir()
    ine = '<inertial><origin xyz="0.01 0.002 0.003"/><mass value="{}"/><inertia ixx="1e-3" ixy="1e-5" ixz="0" iyy="2e-3" iyz="2e-5" izz="1.5e-3"/></inertial>'
    body = ""
    for k, (n, ms) in enumerate(world.items()):
        m = trimesh.util.concatenate([x.copy() for x in ms])
        m.apply_translation(-np.asarray(origin[n], float))
        m.export(tmp_path / "m" / f"{n}.stl")
        body += (f'<link name="{n}">{ine.format(0.5 + k)}<visual><geometry><mesh filename="m/{n}.stl"/></geometry><material name="c{k}"><color rgba="0 {k * 0.2} 1 1"/></material></visual></link>\n')
    ref = tmp_path / "toy.urdf"
    ref.write_text(f"""<robot name="toy">{body}
<joint name="shoulder" type="revolute"><parent link="base"/><child link="arm"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/><limit lower="-2.8" upper="1.5" effort="27" velocity="50"/></joint>
<joint name="wrist" type="fixed"><parent link="arm"/><child link="palm"/><origin xyz="0.35 0 0.03"/></joint>
<joint name="fl" type="prismatic"><parent link="palm"/><child link="left"/><axis xyz="0 1 0"/><limit lower="0" upper="0.05" effort="8" velocity="0.08"/></joint>
<joint name="fr" type="prismatic"><parent link="palm"/><child link="right"/><axis xyz="0 1 0"/><limit lower="-0.05" upper="0" effort="8" velocity="0.08"/><mimic joint="fl" multiplier="-1" offset="0"/></joint></robot>""")
    z, parts, truth = {}, [], {}
    for n, ms in world.items():
        for m in ms:
            i, v = len(parts), np.asarray(m.vertices) * [-1, -1, 1] + [0.004, 0.0, 0.003]
            z[f"v{i}"], z[f"f{i}"] = v, np.asarray(m.faces)
            mm = v * 1e3
            parts.append({"id": i, "name": f"p{i}", "group": "toy", "kind": "part", "vol_cm3": float(m.volume) * 1e6, "bbox_mm": [*mm.min(0).tolist(), *mm.max(0).tolist()]})
            truth[i] = n
    return ref, z, parts, truth


def test_the_references_robot_is_taken_over_and_exported_the_same(tmp_path):
    """from_reference: each part in the link whose mesh it lies on (the STEP turned and shifted), and the URDF made from it has the
    reference's links, joints (fixed, mimic), frames, limits and inertias by name; a changed one is told apart; another robot refused."""
    import numpy as np
    import pytest

    from model_crafter.frames import reframe
    from model_crafter.reference import from_reference, ref_path, same_robot
    from model_crafter.review import agreement, compare_spec, make_agree
    from model_crafter.urdf_builder import build

    ref, z, parts, truth = _toy(tmp_path)

    class Z(dict):
        files = property(lambda s: list(s))

    class M:
        spec = {}

        def meshes(self):
            return Z(z)
    M.parts = parts
    spec, rep = from_reference(M(), ref, log=lambda s: None)
    assert rep["yaw_deg"] == 180 and rep["fit_mm"] < 0.05 and not rep["left_out"]
    assert {i: L["name"] for L in spec["links"] for i in L["parts"]} == truth
    assert spec["tip"]["link"] == "palm" and spec["colors"]["1"] == "#0033ff"
    r = build(spec, Z(z), parts, tmp_path / "out", {"aluminium 6061-T6": {"rho": 2700.0}}, collision="hull")
    reframe(r["urdf"], spec, {L["name"]: L["name"] for L in spec["links"]})
    s = same_robot(r["urdf"], ref)
    assert s["same"] and s["links"] == [5, 5] and s["joints"] == [4, 4], s
    assert agreement(r["urdf"], ref)["agree"]
    lm = {L["name"]: (L["inertial"]["mass"], 0) for L in spec["links"]}
    assert compare_spec(spec, lm, ref)["agree"]   # (the palm, fixed to the arm, counted with it)
    # the builder's own weighing: told beside the inertials given, and written in their place when asked (build.inertia: parts)
    from model_crafter.export import own_build

    assert {w["link"]: w["mass_pct"] for w in r["weighed"]}["base"] == pytest.approx(100 * (0.2 * 0.1 * 0.1 * 2700 / 0.5 - 1), abs=0.1)
    typed = {**spec, "links": [{**L, "mass_kg": L["inertial"]["mass"]} for L in spec["links"]], "build": {"inertia": "parts"}}
    M.meshes = lambda self: Z(z)
    own = same_robot(own_build(M(), typed, tmp_path / "own", "hull", False)["urdf"], tmp_path / "out" / "toy.urdf")
    assert own["worst"]["mass_kg"] < 1e-6 and own["worst"]["com_mm"] > 1 and not own["same"]
    # corrections: the parts weighed plus what they miss is the reference's link again, and a part made heavier adds its own weight
    import json

    from model_crafter.calibrate import calibrate, clean

    live = json.loads(json.dumps(spec))
    rows = calibrate(M(), live)
    assert len(rows) == 5 and not any(L["inertial"] for L in live["links"]) and all(clean(L["correction"]) == L["correction"] for L in live["links"])
    u = own_build(M(), live, tmp_path / "live", "hull", False)
    reframe(u["urdf"], live, {L["name"]: L["name"] for L in live["links"]})
    assert same_robot(u["urdf"], ref)["same"] and len(u["corrected"]) == 5
    arm = next(L for L in live["links"] if L["name"] == "arm")
    heavy = {**live, "part_mass": {str(arm["parts"][1]): {"kg": float(z[f"v{arm['parts'][1]}"].size and 0.05 * 0.07 * 0.02 * 2700 + 0.25)}}}
    u = own_build(M(), heavy, tmp_path / "heavy", "hull", False)
    reframe(u["urdf"], heavy, {L["name"]: L["name"] for L in heavy["links"]})
    d = same_robot(u["urdf"], ref)
    assert d["worst"]["mass_kg"] == pytest.approx(0.25, abs=1e-4) and all(x.startswith("arm:") for x in d["diffs"])
    kept, done = make_agree(spec, lm, ref, ["inertias"])
    assert [L["inertial"] for L in kept["links"]] == [L["inertial"] for L in spec["links"]] and "left as they are" in done[0]   # (not counted twice)
    text = open(r["urdf"]).read()
    for a, b in (('upper="1.5"', 'upper="1.4"'), ("<mimic", "<mimic2"), ('"palm"', '"hand"')):
        assert a in text
        (tmp_path / "bad.urdf").write_text(text.replace(a, b).replace("</mimic>", "</mimic2>"))
        assert not same_robot(tmp_path / "bad.urdf", ref)["same"]
    far = {k: (v * [1.0, 1.0, 1.6] if k[0] == "v" else v) for k, v in z.items()}   # (another robot)
    M.meshes = lambda self: Z(far)
    with pytest.raises(ValueError, match="does not lie"):
        from_reference(M(), ref, log=lambda s: None)
    assert ref_path("$NOWHERE_AT_ALL/x.urdf") is None and np.isfinite(rep["fit_mm"])


def test_a_saved_builder_config_is_found_for_its_step_and_loaded(tmp_path, monkeypatch):
    """configs: a robot saved for the same assembly is found by its parts (renumbered here), not for another; loading it keeps the robot
    before; an output folder with no robot takes it by itself (Model.load's rule), one with a robot does not."""
    import json

    from model_crafter import configs
    from model_crafter.model import Model

    step = tmp_path / "arm.step"
    step.write_text("x")
    part = lambda i, n, x, v: {"id": i, "name": n, "group": "", "kind": "part", "vol_cm3": v, "bbox_mm": [x, 0, 0, x + 10, 10, 10]}   # noqa: E731
    parts = [part(0, "base", 0, 1.0), part(1, "arm", 50, 2.0), part(2, "extra", 90, 3.0)]
    monkeypatch.setattr(configs, "REPO", tmp_path)
    monkeypatch.setenv("STUDIO_EXAMPLES", str(tmp_path / "none"))
    (tmp_path / "examples/arm").mkdir(parents=True)
    (tmp_path / "examples/junk").mkdir()
    J = {"name": "elbow", "type": "revolute", "axis": [0, 1, 0], "origin_mm": [50, 0, 0], "lower": -90, "upper": 90, "effort": 5, "velocity": 2, "mimic": {"joint": "x", "multiplier": -1, "offset": 0}}
    cfg = {"name": "saved", "links": [{"name": "b", "parts": [7]}, {"name": "a", "parts": [4], "parent": "b", "joint": J}], "source": {"file": "arm.step", "stamp": "else"},
           "refs": {"7": parts[0], "4": parts[1]}, "build": {"engine": "own", "collision": "hull"}, "reference": "$X/r.urdf"}
    f = tmp_path / "examples/arm/robot.json"
    f.write_text(json.dumps(cfg))
    (tmp_path / "examples/junk/robot.json").write_text("[1]")
    m = Model(step, tmp_path / "out")
    m.parts = parts
    found = configs.find(m.step, parts)
    assert [c["path"] for c in found] == [str(f)] and found[0]["kept"] == 2 and found[0]["joints"] == ["elbow"]
    assert configs.find(m.step, [part(0, "other", 500, 9.0)]) == []
    r = configs.load(m, f, log=lambda s: None)
    assert [L["parts"] for L in m.spec["links"]] == [[0], [1]] and m.spec["links"][1]["joint"]["mimic"]["multiplier"] == -1
    assert m.spec["build"] == {"engine": "own", "collision": "hull"} and m.spec["reference"] == "$X/r.urdf" and r["lost"] == [] and "before" not in r
    assert "before" in configs.load(m, f, log=lambda s: None) and len(list((tmp_path / "out").glob("robot.before-*.json"))) == 1


def test_the_rebots_config_is_whole():
    """examples/rebot_b601_dm/robot.json: Seeed's links, joints and limits, every part's identity with it, no path of this machine."""
    import math
    from pathlib import Path

    from model_crafter import configs

    f = Path(__file__).resolve().parents[1] / "examples/rebot_b601_dm/robot.json"
    s = configs.read(f)
    by = {(L["joint"] or {}).get("name"): L for L in s["links"]}
    assert len(s["links"]) == 10 and [n for n in by if n] == ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "end_joint", "finger_left", "finger_right"]
    assert abs(math.radians(by["joint1"]["joint"]["lower"]) + 2.8) < 1e-9 and by["finger_right"]["joint"]["mimic"]["joint"] == "finger_left"
    motors = {i: s["part_mass"][i]["kg"] for i, p in s["refs"].items() if p["name"].startswith("DM-J43")}
    assert sorted(motors.values()) == [0.3] * 4 + [0.375] * 3   # (their datasheets')
    assert all(L["correction"] and not L.get("inertial") and not L.get("mass_kg") for L in s["links"])
    assert {str(i) for L in s["links"] for i in L["parts"]} == set(s["refs"]) and len(s["refs"]) == 326
    assert "/home/" not in f.read_text(encoding="utf-8") and s["build"]["collision"] == "hull"


def test_an_edit_that_moves_a_link_takes_its_joint_inertia_and_correction_along(tmp_path):
    """A link all of whose parts were moved by one matrix: its joint, given inertial, correction, frame and the tool point go along,
    so weighing the moved parts with the moved correction gives the moved link; one moved in part keeps its joint, and says so."""
    import numpy as np

    from model_crafter import calibrate
    from model_crafter.frames import frame_matrix
    from model_crafter.model import Model

    rng = np.random.default_rng(3)
    A = rng.normal(size=(3, 3))
    I0, Iw, c0, cw = A @ A.T * 1e-3, np.diag([1e-3, 2e-3, 1.5e-3]), np.array([.1, .02, .3]), np.array([.11, 0, .29])
    corr = calibrate.make((1.2, c0, I0), (0.9, cw, Iw), "test")
    J = lambda n, o: {"name": n, "type": "revolute", "axis": [0, 0, 1], "origin_mm": o, "lower": -90, "upper": 90}   # noqa: E731

    class M:
        spec_file, step, cache = tmp_path / "robot.json", tmp_path / "a.step", tmp_path / "a-1"
        parts = [{"id": i, "name": f"P{i}", "vol_cm3": 1.0, "bbox_mm": [0, 0, 0, 1, 1, 1]} for i in range(5)]
        spec = {"origin_mm": [0, 0, 0], "tip": {"link": None, "point_mm": [10, 0, 0], "frame": None}, "links": [
            {"name": "base", "parts": [0], "parent": None},
            {"name": "arm", "parts": [1, 2], "parent": "base", "joint": J("j1", [1, 2, 3]), "correction": corr, "frame": {"z": "joint", "x": "+x"}},
            {"name": "hand", "parts": [3, 4], "parent": "arm", "joint": J("j2", [5, 5, 5]), "inertial": {"mass": 1.0, "com_mm": [1, 0, 0], "I": np.eye(3).tolist(), "from": ""}}]}

        def meshes(self):
            return type("Z", (), {"files": []})()

    c, s = np.cos(.4), np.sin(.4)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = [[1, 0, 0], [0, c, -s], [0, s, c]], [20, 0, -7]
    R, m = T[:3, :3], M()
    F0 = frame_matrix(m.spec["links"][1]["frame"], m.spec["links"][1]["joint"])
    said = Model.save_spec_after_edit(m, [], {"1": T.tolist(), "2": T.tolist(), "3": T.tolist()})
    arm, hand = m.spec["links"][1:]
    assert np.allclose(arm["joint"]["axis"], R[:, 2]) and np.allclose(arm["joint"]["origin_mm"], R @ [1, 2, 3] + T[:3, 3])
    assert np.allclose(frame_matrix(arm["frame"], arm["joint"]), R @ F0)
    mass, com, I = calibrate.add(arm, 0.9, R @ cw + T[:3, 3] * 1e-3, R @ Iw @ R.T)
    assert mass == pytest.approx(1.2) and np.allclose(com, R @ c0 + T[:3, 3] * 1e-3, atol=1e-9) and np.allclose(I, R @ I0 @ R.T, atol=1e-9)
    assert hand["joint"]["origin_mm"] == [5, 5, 5] and m.spec["tip"]["point_mm"] == [10, 0, 0]
    assert any("1 of its 2 parts" in x for x in said) and any("given inertia" in x for x in said)
    said = Model.save_spec_after_edit(m, [], {str(i): T.tolist() for i in (3, 4)})
    assert np.allclose(hand["joint"]["origin_mm"], R @ [5, 5, 5] + T[:3, 3]) and np.allclose(hand["inertial"]["com_mm"], R @ [1, 0, 0] + T[:3, 3])
    assert np.allclose(m.spec["tip"]["point_mm"], R @ [10, 0, 0] + T[:3, 3]) and said == ["hand moved with its joint"]


def test_joint_sim_followers_and_loads_after_a_change():
    """A joint that mimics another follows it and takes no command; the loads are there at once after the robot is changed at rest."""
    from model_crafter.sim import JointSim

    f = lambda n, mi=None: {"name": n, "type": "prismatic", "axis": [0, 0, 1], "origin_mm": [0, 0, 0], "lower": -50, "upper": 50, "effort": 9,   # noqa: E731
                            "velocity": 0.1, **({"mimic": mi} if mi else {})}
    spec = {"links": [{"name": "base", "parts": [], "parent": None}, {"name": "a", "parts": [], "parent": "base", "joint": f("fa")},
                      {"name": "b", "parts": [], "parent": "base", "joint": f("fb", {"joint": "fa", "multiplier": -1.0, "offset": 0.0})}]}
    mass = {"base": (1, [0, 0, 0]), "a": (0.5, [0, 0, 0]), "b": (0.5, [0, 0, 0])}
    s = JointSim(spec, mass)
    s.rebuild(spec, mass)
    assert [round(abs(j["load"]), 3) for j in s.state()["joints"]] == [4.905, 4.905]
    s.command({"fa": 40, "fb": 5})
    for _ in range(500):
        s.step(0.02)
        assert s.joints[1]["q"] == -s.joints[0]["q"]
    st = s.state()["joints"]
    assert st[0]["q"] == 40.0 and st[1]["q"] == -40.0 and st[1]["follows"] == "fa" and st[0]["follows"] is None
    s.sweep()
    assert len(s.queue) == 3   # (the leader's alone)
    spec["links"][1]["joint"]["mimic"] = {"joint": "fb"}   # each follows the other: no leader, so neither follows for ever
    s.rebuild(spec, mass)


def test_links_from_a_file_with_no_sub_assemblies():
    from model_crafter.model import links_from_subs

    class M:
        parts = [{"id": i, "name": f"IRB1200GEN2_5kg-910_00_{n}", "group": "ASM", "kind": "part"} for i, n in
                 enumerate(["Link02L_CAD", "BASE_CAD", "Working-space", "Link10_CAD", "Link01_CAD"])] + [{"id": 9, "name": "M3", "group": "ASM", "kind": "small"}]

    L = links_from_subs(M())
    assert [(x["name"], x["parts"], x["parent"]) for x in L] == [("base", [1], None), ("link01_cad", [4], "base"), ("link02l_cad", [0], "link01_cad"),
                                                                ("link10_cad", [3], "link02l_cad")]
    M.parts = M.parts[:1]
    with pytest.raises(ValueError, match="by hand"):
        links_from_subs(M())


def test_the_solidcraft_views_changes_become_edits_and_its_parts_are_found_again(tmp_path):
    """What was changed in the page's SolidCraft view (design.py): a part's file, moves, a deletion, a new part -> the next STEP version;
    the design's placements are found again on that version's parts, numbered anew."""
    pytest.importorskip("OCP")
    from types import SimpleNamespace

    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location

    from model_crafter import design, solidcraft
    from model_crafter.assembly_edit import _empty, _one, _write, edit
    from model_crafter.step_parts import scan_ocp

    box = lambda x, y, z, dx, dy, dz: BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape()  # noqa: E731
    doc, st = _empty()
    top = st.NewShape()
    TDataStd_Name.Set_s(top, TCollection_ExtendedString("TOP"))
    for name, sh in (("A", box(0, 0, 0, 10, 10, 10)), ("B", box(50, 0, 0, 20, 10, 10)), ("C", box(100, 0, 0, 30, 10, 10)), ("D", box(150, 0, 0, 40, 10, 10))):
        lab = st.AddShape(_one([sh]), False)
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(name))
        TDataStd_Name.Set_s(st.AddComponent(top, lab, TopLoc_Location()), TCollection_ExtendedString(name))
    st.UpdateAssemblies()
    src = tmp_path / "a.step"
    _write(doc, str(src))

    def model(step, out):
        info = scan_ocp(step, tmp_path / out)
        parts = info["parts"] if isinstance(info, dict) else info
        return SimpleNamespace(parts=parts, step=step, out=tmp_path, part=lambda i: next(p for p in parts if p["id"] == i),
                               meshes=lambda: SimpleNamespace(files=[]))

    m = model(src, "c1")
    ids = {p["name"]: p["id"] for p in m.parts}
    bodies = [{"name": p["name"], "path": [2, 10 + p["id"]], "bbox": p["bbox_mm"], "volume_mm3": p["vol_cm3"] * 1e3} for p in m.parts]
    paths, missing = design.placements(m, bodies)
    assert not missing and paths[ids["A"]] == [2, 10 + ids["A"]]

    steps = tmp_path / "steps"
    steps.mkdir()

    def write(name, sh):
        w = STEPControl_Writer()
        w.Transfer(sh, STEPControl_AsIs)
        w.Write(str(steps / name))
        return str(steps / name)

    change = {"changed": [{"id": ids["A"], "step": write("a.step", box(0, 0, 0, 10, 10, 5))}],
              "moved": [{"id": ids["B"], "matrix": [[1, 0, 0, 0], [0, 1, 0, 7], [0, 0, 1, 0]]}],
              "deleted": [ids["C"]],
              "added": [{"name": "Body1", "step": write("n.step", box(0, 60, 0, 5, 5, 5)), "path": ["root:Body1"], "bbox": [0, 60, 0, 5, 65, 5], "volume_mm3": 125}]}
    ops = design.ops(m, change)
    assert [o["op"] for o in ops] == ["delete", "move", "reshape", "insert"]
    dest = steps / "a.e1.step"
    res = edit(str(src), str(dest), {"parts": {str(p["id"]): p["path"] for p in m.parts}, "ops": ops}, log=lambda s: None)
    after = model(dest, "c2")
    now = {p["name"]: p for p in after.parts}
    assert set(now) == {"A", "B", "D", "Body1"}
    assert now["A"]["vol_cm3"] == pytest.approx(0.5) and now["B"]["bbox_mm"][1] == pytest.approx(7, abs=0.01)
    new = design.bodies_after(m, bodies, paths, change, res)
    paths2, missing2 = design.placements(after, new)
    assert not missing2
    assert {n: paths2[p["id"]] for n, p in now.items()} == {"A": paths[ids["A"]], "B": paths[ids["B"]], "D": paths[ids["D"]], "Body1": ["root:Body1"]}

    # the design kept with a STEP is found for that STEP only
    (tmp_path / "x.sc").write_bytes(b"sc")
    design.keep(after, tmp_path / "x.sc", new)
    assert design.find(after)["bodies"] == new and design.find(m) is None
    dest.write_bytes(dest.read_bytes() + b"\n")
    assert design.find(after) is None

    for bad in ({"changed": [{"id": ids["A"], "step": str(src)}]},                     # a file the page did not send
                {"moved": [{"id": 999, "matrix": np.eye(4)[:3].tolist()}]},            # a part of another file
                {"deleted": [ids["A"]], "moved": [{"id": ids["A"], "matrix": np.eye(4)[:3].tolist()}]}):
        with pytest.raises(ValueError):
            design.ops(m, bad)
    with pytest.raises(RuntimeError, match="mirrored"):
        edit(str(src), str(steps / "m.step"), {"parts": {str(p["id"]): p["path"] for p in m.parts},
             "ops": [{"op": "move", "ids": [ids["B"]], "matrix": [[-1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]}]}, log=lambda s: None)
    # a sub-assembly placed twice shows the same placement ids twice: told apart by the whole path
    two = [{"id": 1, "name": "P", "bbox_mm": [0, 0, 0, 1, 1, 1], "vol_cm3": 0.001}, {"id": 2, "name": "P", "bbox_mm": [50, 0, 0, 51, 1, 1], "vol_cm3": 0.001}]
    got, _ = solidcraft.match(two, [{"name": "P", "path": [a, 9], "bbox": q["bbox_mm"], "volume_mm3": 1.0} for a, q in zip((3, 4), two)])
    assert got[1][1] == [3, 9] and got[2][1] == [4, 9]
    # equal names renumbered by an editor, and a screw of 18.26 mm³ that our list rounds to 18: still found, by place and volume
    got, _ = solidcraft.match([{"id": 1, "name": "KM3-7", "bbox_mm": [0, 0, 0, 6, 2, 6], "vol_cm3": 0.018}], [{"name": "KM3-8", "path": [1], "bbox": [0, 0, 0, 6, 2, 6], "volume_mm3": 18.26}])
    assert got[1][1] == [1]


def test_an_edited_part_used_many_times_goes_on_sharing_one_shape(tmp_path):
    """Four copies of a part (one turned) come back changed, each as a file in the world (the FreeCAD view): the same change is one
    definition again; a copy cut across instead of along, which leaves volume, area and centre as they were, gets its own."""
    pytest.importorskip("OCP")
    import math

    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location

    from model_crafter.assembly_edit import _empty, _one, _write, edit
    from model_crafter.step_parts import scan_ocp

    def at(k):
        t, turn = gp_Trsf(), gp_Trsf()
        t.SetTranslation(gp_Vec(50 * k, 0, 0))
        turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), math.pi / 2 if k == 3 else 0.0)
        return TopLoc_Location(t.Multiplied(turn))

    block = BRepPrimAPI_MakeBox(gp_Pnt(-10, -10, 0), 20, 20, 10).Shape()
    doc, st = _empty()
    top, lab = st.NewShape(), st.AddShape(_one([block]), False)
    TDataStd_Name.Set_s(lab, TCollection_ExtendedString("NUT"))
    for k in range(4):
        TDataStd_Name.Set_s(st.AddComponent(top, lab, at(k)), TCollection_ExtendedString("NUT"))
    st.UpdateAssemblies()
    src, dest = tmp_path / "a.step", tmp_path / "b.step"
    _write(doc, str(src))
    parts = scan_ocp(src, tmp_path / "c1", log=lambda s: None)["parts"]
    along = BRepAlgoAPI_Cut(block, BRepPrimAPI_MakeBox(gp_Pnt(-20, -2, 5), 40, 4, 10).Shape()).Shape()
    across = BRepAlgoAPI_Cut(block, BRepPrimAPI_MakeBox(gp_Pnt(-2, -20, 5), 4, 40, 10).Shape()).Shape()
    files = {}
    for p in parts:
        k = round((p["bbox_mm"][0] + p["bbox_mm"][3]) / 100)
        w = STEPControl_Writer()
        w.Transfer((across if k == 1 else along).Moved(at(k)), STEPControl_AsIs)
        files[p["id"]] = str(tmp_path / f"n{k}.step")
        w.Write(files[p["id"]])
    res = edit(str(src), str(dest), {"parts": {str(p["id"]): p["path"] for p in parts}, "ops": [{"op": "reshape", "files": files}]}, log=lambda s: None)
    assert sorted(res["replaced"]) == sorted(files)
    text = dest.read_text()
    assert text.count("PRODUCT('NUT'") == 2 and text.count("MANIFOLD_SOLID_BREP(") == 2
    assert "PCURVE(" not in text   # (they made the file more than twice as big, and bigger with every edit)
    after = scan_ocp(dest, tmp_path / "c2", log=lambda s: None)["parts"]
    assert len(after) == 4 and all(p["vol_cm3"] == pytest.approx(3.6, abs=2e-3) for p in after)
    boxes = lambda ps: sorted([round(v) + 0 for v in p["bbox_mm"]] for p in ps)   # noqa: E731
    assert boxes(after) == boxes(parts)


def test_the_freecad_view_is_served_isolated_and_its_parts_checked(tmp_path, monkeypatch):
    from model_crafter import app, design

    good = {"name": "A", "path": ["Robot", "A"], "bbox": [0, 0, 0, 1, 1, 1], "volume_mm3": 1}
    assert design.clean_bodies([good])[0]["path"] == ["Robot", "A"]
    for bad in ({**good, "bbox": [0, 0, 0]}, {**good, "path": []}, {**good, "volume_mm3": float("nan")}):
        with pytest.raises(ValueError):
            design.clean_bodies([bad])
    monkeypatch.setenv("FREECAD_WEB", str(tmp_path))
    monkeypatch.setattr(app, "REPO", tmp_path)
    assert app.freecad_web() is None
    (tmp_path / "freecad-gui.html").write_text("<head></head>")
    assert app.freecad_web() == tmp_path
    assert app.ISOLATED["Document-Isolation-Policy"] == "isolate-and-require-corp"


def test_an_editor_installed_while_the_page_runs_is_served_without_a_restart(tmp_path, monkeypatch):
    from urllib.error import HTTPError
    from urllib.request import urlopen

    from model_crafter import app

    monkeypatch.setenv("FREECAD_WEB", str(tmp_path))
    monkeypatch.setattr(app, "REPO", tmp_path)
    ui = app._webui_class()(title="t", panel=app.WEB / "panel.html", static=app.WEB, host="127.0.0.1", port=0, panel_width=540)
    ui.mounts = {"/freecad/": app.freecad_web}
    ui.start()
    try:
        with pytest.raises(HTTPError):
            urlopen(ui.url + "/freecad/", timeout=5)
        (tmp_path / "freecad-gui.html").write_text("<html><head></head></html>")
        with urlopen(ui.url + "/freecad/", timeout=5) as r:
            assert r.status == 200 and r.headers["Document-Isolation-Policy"] == "isolate-and-require-corp"
        for path in ("/", "/viser/"):   # (the page and the 3D view in it, for a browser that isolates only whole pages)
            with urlopen(ui.url + path, timeout=5) as r:
                assert r.status == 200 and r.headers["Cross-Origin-Embedder-Policy"] == "credentialless" and b"<html" in r.read().lower()
    finally:
        ui.stop()


# ---------------------------------------------------------------- the audit of 2026-12-29
def _boxes(tmp_path, name="a.step", dx=30.0):
    """An assembly: a plate and one screw placed three times, turned."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location

    from model_crafter import assembly_edit as ae

    doc, st = ae._empty()
    called = lambda lab, n: TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n))   # noqa: E731
    top = st.NewShape()
    called(top, "TOP")
    plate, screw = st.AddShape(BRepPrimAPI_MakeBox(80.0, 60.0, 5.0).Shape(), False), st.AddShape(BRepPrimAPI_MakeCylinder(3.0, 12.0).Shape(), False)
    called(plate, "PLATE"), called(screw, "SCREW")
    st.AddComponent(top, plate, TopLoc_Location())
    for k in range(3):
        st.AddComponent(top, screw, TopLoc_Location(ae._trsf([10 + dx * k, 20, 5], {"axis": [1, 0, 0], "deg": 30.0 * k})))
    st.UpdateAssemblies()
    ae._write(doc, str(tmp_path / name))
    return tmp_path / name


def test_a_repeated_part_is_meshed_once_and_stands_right(tmp_path):
    pytest.importorskip("OCP")
    from model_crafter.step_mass import props
    from model_crafter.assembly_edit import _doc
    from model_crafter.step_parts import scan_ocp, xcaf_leaves

    f = _boxes(tmp_path)
    info = scan_ocp(f, tmp_path / "c", log=lambda s: None)
    z = np.load(tmp_path / "c" / "meshes.npz")
    _d, st = _doc(str(f))
    for p, (_n, _g, sh, _c) in zip(info["parts"], xcaf_leaves(st), strict=True):
        e = props(sh)
        assert np.allclose(p["exact"]["com_mm"], e["com_mm"], atol=1e-6) and np.allclose(p["exact"]["I_mm5"], e["I_mm5"], rtol=1e-6, atol=1e-3)
        v = z[f"v{p['id']}"] * 1e3
        bb = np.array(p["bbox_mm"])
        assert (v.min(0) >= bb[:3] - 0.2).all() and (v.max(0) <= bb[3:] + 0.2).all() and np.abs(v.mean(0) - e["com_mm"]).max() < 2.0


def test_the_worker_edits_from_memory_and_survives_a_stop(tmp_path):
    pytest.importorskip("OCP")
    import json

    from model_crafter.worker import Worker

    w, f = Worker(), _boxes(tmp_path)
    try:
        w.run({"do": "scan", "step": str(f), "out": str(tmp_path / "c")})
        parts = json.loads((tmp_path / "c" / "parts.json").read_text())["parts"]
        assert (tmp_path / "c" / "colors.json").is_file()
        job = {"parts": {str(p["id"]): p["path"] for p in parts}, "ops": [{"op": "delete", "ids": [parts[1]["id"]]}]}
        with pytest.raises(RuntimeError, match="unknown edit"):   # (an edit that fails leaves nothing of itself in memory)
            w.run({"do": "edit", "step": str(f), "out": str(tmp_path / "x.step"), "job": {**job, "ops": [*job["ops"], {"op": "no"}]}})
        w.run({"do": "scan", "step": str(f), "out": str(tmp_path / "c")})
        first = w.p
        first.kill()
        first.wait()
        assert w.run({"do": "edit", "step": str(f), "out": str(tmp_path / "b.step"), "job": job})["deleted"] == [parts[1]["id"]]
        assert w.p is not first
        w.run({"do": "scan", "step": str(tmp_path / "b.step"), "out": str(tmp_path / "d")})
        assert len(json.loads((tmp_path / "d" / "parts.json").read_text())["parts"]) == len(parts) - 1
    finally:
        w.close()


def _page(tmp_path, monkeypatch, key=""):
    """The server on a small assembly, and what asks it."""
    import json
    import time
    from urllib.request import Request, urlopen

    from model_crafter import app
    from model_crafter.model import Model

    c = app.Crafter(Model(_boxes(tmp_path), tmp_path / "out"), port=0)
    c.ui.key = key
    c.ui.start()

    def ask(path, body=None, **head):
        head = {**({"X-Webui-Token": c.ui.token, "Content-Type": "application/json"} if body is not None else {}), **head}
        with urlopen(Request(c.ui.url + path, json.dumps(body).encode() if body is not None else None, head), timeout=20) as r:
            return r.status, r.headers, r.read()

    def settled(s=60):
        t = time.time()
        while c.busy or not c.loaded:
            assert time.time() - t < s, c.status
            time.sleep(0.05)
    return c, ask, settled


def test_the_page_is_told_how_much_memory_is_free(tmp_path, monkeypatch):
    """The SolidCraft view is started ahead of the click only when there is room; not known is said as null, not as plenty."""
    pytest.importorskip("OCP")
    import json

    from model_crafter import freecad_native

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        for gb, said in ((7.26, 7.3), (None, None)):
            monkeypatch.setattr(freecad_native, "room", lambda gb=gb: gb)
            assert json.loads(ask("/api/room")[2]) == {"gb": said}
    finally:
        c.ui.stop()


def test_one_thing_at_a_time_and_a_bad_file_leaves_the_open_one(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import json
    from urllib.error import HTTPError

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        other = _boxes(tmp_path, "b.step", dx=20.0)
        n = len(c.model.parts)
        ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
        for path, body in (("/api/open", {"path": str(other)}), ("/api/edit_undo", {}), ("/api/edit", {"ops": [{"op": "delete", "ids": [1]}]}), ("/api/export", {})):
            with pytest.raises(HTTPError):   # (each would have written its robot over the edit's)
                ask(path, body)
        settled()
        assert c.model.step.name == "a.e1.step" and len(c.model.parts) == n
        bad = tmp_path / "bad.step"
        bad.write_text("not a STEP file")
        before = (tmp_path / "out" / "robot.json").read_text()
        ask("/api/open", {"path": str(bad)})
        settled()
        assert c.model.step.name == "a.e1.step" and "stays open" in c.status
        assert json.loads((tmp_path / "out" / "robot.json").read_text())["source"] == json.loads(before)["source"]
        assert json.loads(ask("/api/state")[2])["loaded"]
        ask("/api/edit_undo", {})
        settled()
        assert c.model.step.name == "a.step" and not c._history()
    finally:
        c.ui.stop()


def test_a_request_hidden_in_a_refused_ones_body_is_not_answered(tmp_path, monkeypatch):
    """A page of another site can send any text as a body: it must not be taken for a request of its own, with an Origin made up."""
    import re
    import socket

    from model_crafter import app

    ui = app._webui_class()(title="t", panel=app.WEB / "panel.html", static=app.WEB, host="127.0.0.1", port=0, panel_width=540)
    ui.get("/api/x")(lambda q: {"x": 1})
    ui.post("/api/x")(lambda b: {"got": len(b.get("d", ""))})
    ui.start()

    def send(text):
        s = socket.create_connection(("127.0.0.1", ui.port), timeout=5)
        s.sendall(text.encode())
        d = b""
        while b := s.recv(1 << 16):
            d += b
        s.close()
        return re.findall(r"HTTP/1\.1 (\d+)", d.decode()), d
    try:
        at = f"Host: 127.0.0.1:{ui.port}\r\n"
        own = at + f"Origin: {ui.url}\r\n"
        hidden = f"GET /api/x HTTP/1.1\r\n{own}\r\n"
        evil = f"POST /api/x HTTP/1.1\r\n{at}Origin: http://evil.example\r\nContent-Type: text/plain\r\n"
        for head in (f"Content-Length: {len(hidden)}\r\n", f"Content-Length: 0\r\nContent-Length: {len(hidden)}\r\n", "Transfer-Encoding: chunked\r\n", "Content-Length: x\r\n"):
            codes, _ = send(evil + head + "\r\n" + hidden)
            assert codes in (["403"], ["400"]), head
        for path in ("/api/x", "/viser/", "/nothing"):   # (a GET with a body, an unknown address: the same)
            codes, _ = send(f"GET {path} HTTP/1.1\r\n{own}Content-Length: {len(hidden)}\r\n\r\n{hidden}")
            assert len(codes) == 1, path
        body = '{"d": "%s"}' % ("y" * 200_000)   # (a right one is answered whole)
        codes, d = send(f"POST /api/x HTTP/1.1\r\n{own}X-Webui-Token: {ui.token}\r\nContent-Length: {len(body)}\r\n\r\n{body}")
        assert codes == ["200"] and b'{"got": 200000}' in d
        s = socket.create_connection(("127.0.0.1", ui.port), timeout=5)   # (requests without a body go on over one connection)
        for _ in range(2):
            s.sendall(f"GET /api/x HTTP/1.1\r\n{own}\r\n".encode())
            d = b""
            while not d.endswith(b'{"x": 1}'):
                d += s.recv(4096)
        s.close()
    finally:
        ui.stop()


def test_another_account_of_this_machine_is_refused(monkeypatch):
    import os
    import socket

    from model_crafter import app

    a = socket.create_server(("127.0.0.1", 0))
    b = socket.create_connection(a.getsockname())
    _c, client = a.accept()
    port = a.getsockname()[1]
    who = app.peer_account(client, port)
    if who is None:
        pytest.skip("this system does not tell")
    assert who[0] == os.getuid() and who[1] > 0 and not app.stranger(client, port)
    for seen, no in (((os.getuid() + 1, 5), True), ((0, 5), False), ((0, 0), os.getuid() != 0), (None, False)):
        monkeypatch.setattr(app, "peer_account", lambda c, p, seen=seen: seen)
        assert app.stranger(client, port) == no
    assert not app.stranger(("192.168.1.9", 5), port)   # (another machine: the key is asked there)
    b.close()


def test_two_pages_do_not_write_over_each_other(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import copy
    import json
    from urllib.error import HTTPError

    c, ask, settled = _page(tmp_path, monkeypatch)
    told = []
    try:
        settled()
        monkeypatch.setattr(c.ui, "publish", lambda ev, d: told.append((ev, d)))
        st = json.loads(ask("/api/state")[2])
        a, b = copy.deepcopy(st["spec"]), copy.deepcopy(st["spec"])
        a["links"][0]["material"], b["links"][0]["name"] = "steel S355", "other"
        r = json.loads(ask("/api/spec", {"spec": a, "rev": st["rev"], "of": st["path"]})[2])
        assert r["rev"] != st["rev"] and ("spec", {"rev": r["rev"]}) in told
        with pytest.raises(HTTPError) as e:   # (the other page has not seen that)
            ask("/api/spec", {"spec": b, "rev": st["rev"], "of": st["path"]})
        assert e.value.code == 409 and "changed elsewhere" in e.value.read().decode()
        assert c.model.spec["links"][0]["material"] == "steel S355"
        ask("/api/spec", {"spec": r["spec"], "rev": r["rev"], "of": st["path"]})   # (the first goes on)
        for path, body in (("/api/edit", {"ops": [{"op": "delete", "ids": [0]}]}), ("/api/links_from_subs", {}), ("/api/export", {})):   # (part numbers of another file)
            with pytest.raises(HTTPError) as e:
                ask(path, {**body, "of": "/another.step"})
            assert e.value.code == 409
        assert not c.busy
    finally:
        c.ui.stop()


def test_a_file_spoilt_from_outside_takes_no_work_back(tmp_path, monkeypatch):
    """The edited version saved over with half a file: it stays open as it was, with the robot as it is; an edit that fails is not in Undo Edit's list."""
    pytest.importorskip("OCP")
    import json
    import time

    from model_crafter import app

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
        settled()
        spec = json.loads(ask("/api/state")[2])["spec"]
        spec["links"][0]["material"] = "steel S355"
        ask("/api/spec", {"spec": spec})
        f = c.model.step
        f.write_bytes(f.read_bytes()[:3000])
        t = time.time()
        while "stays open" not in c.status:
            assert time.time() - t < 30, c.status
            time.sleep(0.05)
        settled()
        assert c.model.spec["links"][0]["material"] == "steel S355" and len(c._history()) == 1
        assert json.loads((tmp_path / "out/robot.json").read_text())["links"][0]["material"] == "steel S355"
        assert c._stamp == c._file_stamp(f)   # (not read again and again)
        ask("/api/edit_undo", {})
        settled()
        assert not c._history()
        real = app.WORKER.run

        def spoil(job, *a):   # (the edit is made, its file cannot be read)
            r = real(job, *a)
            if job["do"] == "edit":
                Path(job["out"]).write_text("nothing")
            return r
        monkeypatch.setattr(app.WORKER, "run", spoil)
        ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
        settled()
        assert "stays open" in c.status and c.model.step.name == "a.step" and c._history() == []
    finally:
        c.ui.stop()


def test_undone_edits_files_go_when_asked_and_old_meshes_by_themselves(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import json

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        ask("/api/spec", {"spec": json.loads(ask("/api/state")[2])["spec"]})   # (a robot saved: kept beside each edit)
        for _ in range(5):
            ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
            settled()
        steps = tmp_path / "out/steps"
        assert sorted(Path(s).name for s in c._caches().values()) == ["a.e2.step", "a.e3.step", "a.e4.step", "a.e5.step", "a.step"]   # (e1's: made again when it is opened)
        assert json.loads(ask("/api/leftovers")[2]) == {"mb": 0, "files": []}
        for _ in range(2):
            ask("/api/edit_undo", {})
            settled()
        assert c.model.step.name == "a.e3.step" and len(c.model.meshed) == len(c.model.parts)
        (steps / "mine.step").write_text("x")
        assert json.loads(ask("/api/leftovers")[2])["files"][:2] == ["a.e4.step", "a.e5.step"]
        ask("/api/leftovers", {})
        assert sorted(f.name for f in steps.glob("*.step")) == ["a.e1.step", "a.e2.step", "a.e3.step", "mine.step"] and (steps / "a.e1.before.robot.json").is_file()
        ask("/api/edit_undo", {})
        settled()
        assert c.model.step.name == "a.e2.step"
    finally:
        c.ui.stop()


def test_two_pages_sending_one_name_are_kept_apart(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import base64
    import json

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        def send(who, k, d):
            return json.loads(ask("/api/upload", {"name": "view-1.step", "keep": True, "index": k, "count": 2, "sender": who, "data": base64.b64encode(d).decode()})[2])
        send("one", 0, b"1a")
        send("two", 0, b"2a")
        a = send("one", 1, b"1b")["path"]
        assert Path(a).read_bytes() == b"1a1b"
        Path(a).unlink()   # (the names have the time in seconds)
        assert Path(send("two", 1, b"2b")["path"]).read_bytes() == b"2a2b"
    finally:
        c.ui.stop()


def test_an_export_replaces_only_its_own_folder(tmp_path):
    from types import SimpleNamespace

    out, src = tmp_path / "out", tmp_path / "build"
    (out / "robot").mkdir(parents=True)
    src.mkdir()
    (src / "a.urdf").write_text("1")
    ex.check_folder(out)   # (an empty one)
    (out / "robot/notes.txt").write_text("mine")
    with pytest.raises(ValueError, match="not written by model-crafter"):
        ex.check_folder(out)
    with pytest.raises(ValueError):
        ex.install(out, src / "a.urdf", "a")
    assert (out / "robot/notes.txt").read_text() == "mine"
    (out / "robot/arm.model-crafter.json").write_text("{}")   # (an export from before the mark)
    ex.check_folder(out)
    ex._swap_in(src, out / "robot", mark=True)
    ex.check_folder(out)
    assert sorted(f.name for f in (out / "robot").iterdir()) == [ex.ROBOT_MARK, "a.urdf"] and [d.name for d in out.iterdir()] == ["robot"]
    (out / "project.yaml").write_text("mine: 1")
    with pytest.raises(ValueError, match="project.yaml"):
        ex.check_folder(out)
    # a studio project that is this robot's own folder is not copied onto itself
    ws = tmp_path / "ws"
    (ws / "arm/robot").mkdir(parents=True)
    (ws / "arm" / ex.STUDIO_MARK).write_text("{}")
    with pytest.raises(ValueError, match="own folder"):
        ex.studio_export(SimpleNamespace(step=tmp_path / "a.step", spec_file=tmp_path / "n.json"), ws / "arm/robot", "arm", "arm", workspace=str(ws))
    assert (ws / "arm/robot").is_dir()
    # what is changed during an export is not in it
    f = tmp_path / "robot.json"
    f.write_text('{"links": [1]}')
    m = SimpleNamespace(spec={"links": [1]}, spec_file=f)
    z = ex.frozen(m)
    m.spec["links"].append(2)
    f.write_text('{"links": [1, 2]}')
    assert z.spec == {"links": [1]} and z.spec_text == '{"links": [1]}'


def test_only_the_views_own_files_are_removed_after_an_edit(tmp_path):
    from types import SimpleNamespace

    from model_crafter.app import Crafter

    steps = tmp_path / "out" / "steps"
    steps.mkdir(parents=True)
    sent, kept, mine = steps / "view-3-20261229-101500.step", steps / "gear-20261229-101500.step", tmp_path / "view-3-20261229-101500.step"
    for f in (sent, kept, mine):
        f.write_text("x")
    Crafter._drop_sent(SimpleNamespace(model=SimpleNamespace(out=tmp_path / "out")), [str(sent), str(kept), str(mine), str(steps / ".." / ".." / mine.name)])
    assert not sent.exists() and kept.exists() and mine.exists()


def test_a_file_saved_twice_in_a_second_is_read_again(tmp_path):
    pytest.importorskip("OCP")
    import os

    from model_crafter.model import Model

    f = _boxes(tmp_path)
    os.utime(f, ns=(1_700_000_000_100_000_000,) * 2)
    a = Model(f, tmp_path / "out")
    a.load(log=lambda s: None)
    _boxes(tmp_path, dx=20.0)
    os.utime(f, ns=(1_700_000_000_900_000_000,) * 2)
    b = Model(f, tmp_path / "out")
    b.load(log=lambda s: None)
    assert a.cache == b.cache and a.parts[-1]["bbox_mm"] != b.parts[-1]["bbox_mm"]
    (b.cache / "parts.json").write_text('{"parts": [')   # (a scan cut short, as by a crash)
    d = Model(f, tmp_path / "out")
    d.load(log=lambda s: None)
    assert len(d.parts) == len(b.parts)


def test_the_key_is_asked_from_other_machines_only(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    from http.client import HTTPConnection
    from urllib.error import HTTPError

    from model_crafter import app

    assert app.is_local("127.0.0.1") and app.is_local("localhost") and app.is_local("::1") and not app.is_local("0.0.0.0") and not app.is_local("192.168.1.4")
    c, ask, settled = _page(tmp_path, monkeypatch, key="k3y")
    try:
        for path in ("/", "/api/state", "/viser/", "/static/panel.js", "/?key=wrong"):
            with pytest.raises(HTTPError) as e:
                ask(path)
            assert e.value.code == 401 and c.ui.token.encode() not in e.value.read()
        with pytest.raises(HTTPError):
            ask("/api/view", {"op": "clear"})
        con = HTTPConnection("127.0.0.1", c.ui.port, timeout=5)
        con.request("GET", "/?key=k3y")
        r = con.getresponse()
        cookie = r.getheader("Set-Cookie")
        assert r.status == 303 and "HttpOnly" in cookie and "SameSite=Strict" in cookie
        assert ask("/", Cookie=cookie.split(";")[0])[0] == 200
        settled()
    finally:
        c.ui.stop()


def test_an_editors_files_are_sent_once(tmp_path, monkeypatch):
    from urllib.error import HTTPError
    from urllib.request import Request, urlopen

    from model_crafter import app

    monkeypatch.setenv("FREECAD_WEB", str(tmp_path))
    (tmp_path / "freecad-gui.html").write_text("<html><head></head></html>")
    (tmp_path / "big.js").write_text("1")
    ui = app._webui_class()(title="t", panel=app.WEB / "panel.html", static=app.WEB, host="127.0.0.1", port=0, panel_width=540)
    ui.mounts = {"/freecad/": app.freecad_web}
    ui.start()
    try:
        with urlopen(ui.url + "/freecad/big.js", timeout=5) as r:
            tag = r.headers["ETag"]
        with pytest.raises(HTTPError) as e:
            urlopen(Request(ui.url + "/freecad/big.js", headers={"If-None-Match": tag}), timeout=5)
        assert e.value.code == 304
        (tmp_path / "big.js").write_text("22")
        with urlopen(Request(ui.url + "/freecad/big.js", headers={"If-None-Match": tag}), timeout=5) as r:
            assert r.read() == b"22"
    finally:
        ui.stop()


# ---------------------------------------------------------------- FreeCAD on this machine
def _frame(op, d, mask=b"\x01\x02\x03\x04"):
    n = len(d)
    head = bytes([0x80 | op]) + (bytes([0x80 | n]) if n < 126 else b"\xfe" + n.to_bytes(2, "big") if n < 65536 else b"\xff" + n.to_bytes(8, "big"))
    return head + mask + bytes(x ^ mask[i % 4] for i, x in enumerate(d))


def test_the_screen_is_joined_only_from_this_page(tmp_path, monkeypatch):
    import socket

    from model_crafter import app, freecad_native

    ours, theirs = socket.socketpair()
    monkeypatch.setattr(freecad_native.NATIVE, "screen", lambda: theirs)
    ui = app._webui_class()(title="t", panel=app.WEB / "panel.html", static=app.WEB, host="127.0.0.1", port=0, panel_width=540)
    (tmp_path / "core").mkdir()
    (tmp_path / "core" / "rfb.js").write_text("export default 1")
    ui.mounts = {"/freecad-native/": lambda: tmp_path}
    ui.start()

    def ask(origin, token=ui.token):
        s = socket.create_connection(("127.0.0.1", ui.port), timeout=5)
        s.sendall((f"GET /freecad-native/ws?token={token} HTTP/1.1\r\nHost: 127.0.0.1:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
                   "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n%s\r\n" % (ui.port, f"Origin: {origin}\r\n" if origin else "")).encode())
        f = s.makefile("rb")
        line, head = f.readline(), {}
        while (x := f.readline().strip()):
            k, _, v = x.decode().partition(": ")
            head[k] = v
        return s, f, line, head
    try:
        for bad in (("http://evil.example",), (None,), (ui.url, "guessed"), (ui.url, "")):   # (another site's page; none; not this page)
            s, _f, line, _h = ask(*bad)
            assert b" 403 " in line
            s.close()
        s, f, line, head = ask(ui.url)
        assert b" 101 " in line and head["Sec-WebSocket-Accept"] == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="   # (the standard's own example)
        ours.settimeout(5)
        for d in (b"RFB 003.008\n", b"x" * 300, bytes(range(256)) * 400):
            s.sendall(_frame(2, d))
            got = b""
            while len(got) < len(d):
                got += ours.recv(1 << 20)
            assert got == d
            ours.sendall(d)
            back = b""
            while len(back) < len(d):
                b = f.read(2)
                n = b[1] if b[1] < 126 else int.from_bytes(f.read(2 if b[1] == 126 else 8), "big")
                assert b[0] == 0x82
                back += f.read(n)
            assert back == d
        s.sendall(_frame(9, b"hi"))
        assert f.read(4) == b"\x8a\x02hi"
        s.close()
        f.close()
        assert ours.recv(1) == b""   # (the page gone: the screen's end is closed)
    finally:
        ui.stop()


def test_the_page_can_call_the_views_functions_only(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import json
    from urllib.error import HTTPError

    from model_crafter import freecad_native as fn

    said = []
    monkeypatch.setattr(fn.NATIVE, "call", lambda f, a: said.append((f, a)) or 1)
    monkeypatch.setattr(fn, "room", lambda: 1.2)
    started = []
    monkeypatch.setattr(fn.NATIVE, "start", lambda size: started.append(size) or True)
    monkeypatch.delenv("MC_FREECAD_CHECK", raising=False)
    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        for f in ("check", "_now", "exec", "os"):
            with pytest.raises(HTTPError):
                ask("/api/freecad", {"fn": f, "args": {"code": "1"}})
        assert json.loads(ask("/api/freecad", {"fn": "tick"})[2]) == {"value": 1}
        ask("/api/freecad", {"fn": "open", "args": {"path": "/etc/passwd"}})
        assert said == [("tick", {}), ("open", {"path": str(c.model.step)})]
        assert json.loads(ask("/api/freecad_start", {"width": 900, "height": 700})[2])["little"] == 1.2 and not started   # (little memory: asked first)
        ask("/api/freecad_start", {"width": 900, "height": 700, "force": True})
        assert started == [(900, 700)]
        fn.NATIVE.dir = tmp_path / "mc"
        fn.NATIVE.dir.mkdir()
        (fn.NATIVE.dir / "part-0.step").write_text("a part")
        assert ask(f"/api/freecad_file?path={fn.NATIVE.dir}/part-0.step")[2] == b"a part"
        for bad in ("/etc/passwd", f"{fn.NATIVE.dir}/../a.step", ""):
            with pytest.raises(HTTPError):
                ask(f"/api/freecad_file?path={bad}")
    finally:
        fn.NATIVE.dir = None
        c.ui.stop()


def test_freecad_on_this_machine_opens_edits_and_is_gone_after(tmp_path, monkeypatch):
    from model_crafter import freecad_native as fn

    if fn.folder() is None:
        pytest.skip("FreeCAD is not installed here (tools/get_freecad_native.py)")
    if (fn.room() or 9) < 2:
        pytest.skip("too little memory for FreeCAD")
    f = _boxes(tmp_path)
    before = f.read_bytes()
    N = fn.Native()
    try:
        assert N.call.__self__ is N and N.start((900, 700)) and not N.start((900, 700))
        d = N.dir
        assert (d.stat().st_mode & 0o777) == 0o700 and N.call("again", {"path": str(f)}) == {}
        parts = N.call("open", {"path": str(f)})
        assert len(parts) == 4 and f.read_bytes() == before   # (the robot's own file: read, not removed)
        with N.screen() as s:
            assert s.recv(12).startswith(b"RFB 003")
        key = ".".join(next(p for p in parts if p["name"] == "PLATE")["path"]) + "."
        assert N.call("edit", {"key": key}) == 1
        with pytest.raises(RuntimeError, match="unknown request"):
            N.call("os")
        assert len(N.call("again", {"path": str(f)})["parts"]) == 4 and N.call("again", {"path": "/other.step"})["other"] == "a.step"
    finally:
        N.stop()
    assert not d.exists() and not N.running


def test_freecad_ends_with_a_server_that_is_killed(tmp_path):
    """Not only when it is closed: a killed server runs nothing more, its FreeCAD must see by itself that it is gone."""
    import os
    import signal
    import subprocess
    import sys
    import time

    from model_crafter import freecad_native

    if freecad_native.folder() is None:
        pytest.skip("no FreeCAD here (tools/get_freecad_native.py)")
    code = "from model_crafter.freecad_native import NATIVE as n; import time; n.start((800, 600)); print(n.p.pid, flush=True); time.sleep(99)"
    p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True, env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)})
    pid = 0
    try:
        pid = int(p.stdout.readline())
        p.kill()
        p.wait()
        t = time.time()
        while Path(f"/proc/{pid}").exists() and Path(f"/proc/{pid}/stat").read_text().split()[2] != "Z":
            assert time.time() - t < 10, "FreeCAD is still there"
            time.sleep(0.1)
        pid = 0
    finally:
        p.kill()
        if pid:
            os.kill(pid, signal.SIGKILL)


# ---------------------------------------------------------------- an edit seen from memory, its file checked after
def _slow_check(monkeypatch, spoil=None):
    """The check of an edit's file held until go is set; spoil: what is done to it. -> go, the jobs asked of the worker."""
    import threading

    from model_crafter import app

    go, jobs, real = threading.Event(), [], app.WORKER.run

    def run(job, *a):
        jobs.append(job["do"])
        if job["do"] == "scan" and job["out"].endswith(".check"):
            assert go.wait(30)
            if spoil:
                spoil(job)
            r = real(job, *a)
            return r
        return real(job, *a)
    monkeypatch.setattr(app.WORKER, "run", run)
    return go, jobs


def _until(f, s=30):
    import time

    t = time.time()
    while not f():
        assert time.time() - t < s
        time.sleep(0.02)


def test_an_edit_is_seen_before_its_file_is_checked_and_is_the_same(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import json
    import threading

    from model_crafter import app
    from model_crafter.model import Model

    new = _boxes(tmp_path, "new.step", dx=12.0)
    c, ask, settled = _page(tmp_path, monkeypatch)
    go, jobs = _slow_check(monkeypatch)
    try:
        settled()
        for ops in ([{"op": "move", "ids": [1], "translate": [0, 0, 3]}], [{"op": "insert", "step": str(new), "translate": [0, 90, 0]}],
                    [{"op": "replace", "id": 0, "step": str(new)}], [{"op": "delete", "ids": [1]}]):
            go.clear()
            was = c.model.step
            ask("/api/edit", {"ops": ops})
            _until(lambda: c.model.step != was and c.loaded and c.busy == app.CHECKING)
            m = c.model
            assert json.loads((m.cache / "parts.json").read_text())["unchecked"]
            spec = json.loads(ask("/api/state")[2])["spec"]   # (the robot can be changed meanwhile)
            spec["links"][0]["material"] = "steel S355"
            ask("/api/spec", {"spec": spec})
            done = []
            t = threading.Thread(target=lambda: done.append(ask("/api/leftovers", {})[0]))   # (as an export or another edit: _begin)
            t.start()
            t.join(0.4)
            assert t.is_alive() and not done   # (what needs the file waits)
            go.set()
            t.join(30)
            settled()
            assert c.model is m and c.model.spec["links"][0]["material"] == "steel S355", "opened again: it was not the same"
            info = json.loads((m.cache / "parts.json").read_text())
            fresh = Model(m.step, tmp_path / "fresh")
            fresh.load(log=lambda s: None)
            assert "unchecked" not in info and [p["path"] for p in info["parts"]] == [p["path"] for p in fresh.parts]
            assert app.same_scan(info["parts"], fresh.parts) == "" and not list(m.cache.parent.glob("*.check"))
            assert done == [200]
        assert jobs.count("show") == 4
    finally:
        go.set()
        c.ui.stop()


def test_an_edit_whose_file_cannot_be_read_back_is_taken_back(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import json
    import threading
    from urllib.error import HTTPError

    from model_crafter import app

    c, ask, settled = _page(tmp_path, monkeypatch)
    go, _ = _slow_check(monkeypatch, lambda job: Path(job["step"]).write_text("nothing"))
    told = []
    try:
        settled()
        spec = json.loads(ask("/api/state")[2])["spec"]
        spec["links"][0]["material"] = "copper"
        ask("/api/spec", {"spec": spec})
        monkeypatch.setattr(c.ui, "publish", lambda ev, d: told.append((ev, d)))
        ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
        _until(lambda: c.busy == app.CHECKING)
        spec = json.loads(ask("/api/state")[2])["spec"]
        spec["links"][0]["material"] = "steel S355"
        ask("/api/spec", {"spec": spec})
        said = []

        def late():
            try:
                ask("/api/edit", {"ops": [{"op": "delete", "ids": [1]}]})
            except HTTPError as e:
                said.append(e.code)
        t = threading.Thread(target=late)   # (asked of the edit that is soon gone)
        t.start()
        t.join(0.4)
        assert t.is_alive()
        go.set()
        t.join(30)
        assert said == [409]
        settled()
        assert c.model.step.name == "a.step" and c._history() == [] and c.model.spec["links"][0]["material"] == "copper"
        assert json.loads((tmp_path / "out/steps/a.e1.unsaved.robot.json").read_text())["links"][0]["material"] == "steel S355"
        assert "taken back" in [d for ev, d in told if ev == "loaded"][-1]["failed"] and "taken back" in c.status
    finally:
        go.set()
        c.ui.stop()


def test_an_edit_that_reads_otherwise_is_opened_from_its_file(tmp_path, monkeypatch):
    """The file is what counts: other parts in it than those seen, or a server gone before its check."""
    pytest.importorskip("OCP")
    import json

    from model_crafter import app
    from model_crafter.model import Model

    c, ask, settled = _page(tmp_path, monkeypatch)
    go, _ = _slow_check(monkeypatch)
    try:
        settled()
        ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
        _until(lambda: c.busy == app.CHECKING)
        m = c.model
        half = Model(m.step, c.model.out)   # (another server, on what this one would leave behind)
        assert json.loads((half.cache / "parts.json").read_text())["unchecked"]
        m.parts[1]["name"] = "another"
        go.set()
        settled()
        assert c.model is not m and c.model.step == m.step and len(c._history()) == 1 and "another" not in [p["name"] for p in c.model.parts]
        info = json.loads((m.cache / "parts.json").read_text())
        (m.cache / "parts.json").write_text(json.dumps({**info, "unchecked": True, "parts": info["parts"][:1]}))
        half.load(log=lambda s: None)
        assert len(half.parts) == len(info["parts"]) and "unchecked" not in half.info
    finally:
        go.set()
        c.ui.stop()


def test_same_scan_allows_what_writing_a_step_changes_and_nothing_more():
    import copy

    from model_crafter.step_parts import same_scan

    a = [{"name": n, "group": "g", "faces": 6, "ext_mm": [20.0, 10.0, 5.0], "bbox_mm": [0.0, 0.0, 0.0, 20.0, 10.0, 5.0],
          "exact": {"vol_mm3": 1000.0, "com_mm": [10.0, 5.0, 2.5], "I_mm5": [[10416.0, 0, 0], [0, 35416.0, 0], [0, 0, 41666.0]]}} for n in "ab"]

    def of(f):
        b = copy.deepcopy(a)
        f(b)
        return same_scan(a, b)
    assert of(lambda b: b[1]["exact"].update(vol_mm3=1000.14, com_mm=[10.0008, 5.0, 2.5])) == ""   # (measured on the reBot)
    for f in (lambda b: b[1]["exact"].update(vol_mm3=1002.0), lambda b: b[1]["exact"].update(com_mm=[10.01, 5.0, 2.5]), lambda b: b[1].update(faces=5),
              lambda b: b[1]["exact"]["I_mm5"][0].__setitem__(1, 100.0), lambda b: b[1].update(bbox_mm=[0.0, 0.0, 0.0, 20.0, 10.0, 5.3]),
              lambda b: b.reverse(), lambda b: b.pop()):
        assert of(f)


def test_undo_is_only_of_the_open_file_and_an_old_design_job_does_not_speak_for_it(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    from urllib.error import HTTPError

    from model_crafter import app, solidcraft

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        first = c.model
        ask("/api/edit", {"ops": [{"op": "move", "ids": [1], "translate": [0, 0, 3]}]})
        _until(lambda: c.model is not first and not c.busy)
        c.open_step(first.step)   # (as a server started again on the first file)
        settled()
        robot = c.model.spec_file.read_text()
        with pytest.raises(HTTPError) as e:
            ask("/api/edit_undo", {})
        assert "open that one to undo it" in e.value.read().decode() and c.model.step == first.step
        assert len(c._history()) == 1 and c.model.spec_file.read_text() == robot
        old = app.Model(tmp_path / "out/steps/a.e1.step", c.model.out)
        c.design_job = {"state": "running", "log": "mine", "step": str(c.model.step)}
        monkeypatch.setattr(solidcraft, "prepare", lambda m, say: say("the other one"))
        c._make_design(old)
        assert c.design_state()["log"] == "mine"
        c._make_design(c.model)
        assert c.design_job["state"] == "ready"
    finally:
        c.ui.stop()


# ---------------------------------------------------------------- a fixed asset of robotnode's world
def _bin(t=0.01):
    """An open bin, 0.4 x 0.3 x 0.2 m, its walls and floor t thick (watertight, no booleans)."""
    import trimesh
    from shapely.geometry import box as rect

    floor = trimesh.creation.extrude_polygon(rect(0, 0, .4, .3), t)
    wall = trimesh.creation.extrude_polygon(rect(0, 0, .4, .3).difference(rect(t, t, .4 - t, .3 - t)), .2 - t)
    wall.apply_translation([0, 0, t])
    return floor, wall


def test_a_part_collides_as_what_it_is():
    trimesh = pytest.importorskip("trimesh")
    from model_crafter.asset import _box, _rot, _rpy, cut_boxes, fit_part

    R = _rot([0.3, -0.5, 1.1])
    assert np.allclose(_rot(_rpy(R)), R)
    for p in (np.pi / 2, -np.pi / 2):   # (straight up or down)
        Q = _rot([0.4, p, 0.0])
        assert np.allclose(_rot(_rpy(Q)), Q, atol=1e-7)

    def turned(m, by=None):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = (R if by is None else by), [1, 2, 3]
        m.apply_transform(T)
        return m
    how, s, _ = fit_part(trimesh.creation.box([1.2, .8, .04]))
    assert how == "box" and np.allclose(s[0]["size"], [1.2, .8, .04]) and np.allclose(s[0]["R"], np.eye(3))
    how, s, _ = fit_part(turned(trimesh.creation.box([1.2, .8, .04])))
    assert how == "box" and np.allclose(sorted(s[0]["size"]), [.04, .8, 1.2], atol=1e-6) and np.allclose(s[0]["pos"], [1, 2, 3], atol=1e-6)
    how, s, _ = fit_part(turned(trimesh.creation.cylinder(.05, .6, sections=64)))
    assert how == "cylinder" and np.allclose(s[0]["size"], [.05, .6], atol=1e-4) and abs(s[0]["R"][:, 2] @ R[:, 2]) > .99999
    wall = _bin()[1]
    how, s, _ = fit_part(wall)
    assert how == "boxes" and len(s) == 4 and sum(np.prod(b["size"]) for b in s) == pytest.approx(wall.volume, rel=1e-6)
    tube = trimesh.creation.annulus(.018, .02, 1.0)
    assert fit_part(tube)[0] == "bar"   # (slim: closed)
    ring = trimesh.creation.annulus(.25, .3, .2)
    assert cut_boxes(ring, ring.volume, np.eye(3)) is None   # (round: not boxes)
    assert _box([0, 0, 0], [1, 2, 3])["size"] == [1, 2, 3]


def _asset_model(tmp_path):
    """A model of a bin on a plate, far from its file's origin: made of meshes, no STEP read."""
    from types import SimpleNamespace

    import trimesh

    plate = trimesh.creation.box([1.0, .6, .02])
    plate.apply_translation([5, 5, 1])
    floor, wall = (m.apply_translation([4.8, 4.85, 1.01]) or m for m in _bin())
    screw = trimesh.creation.cylinder(.003, .01)
    screw.apply_translation([5.4, 5, 1.015])
    parts, arr = [], {}
    for i, (n, m) in enumerate([("plate", plate), ("bin floor", floor), ("bin wall", wall), ("screw", screw)]):
        parts.append({"id": i, "name": n, "kind": "small" if n == "screw" else "part", "exact": {"vol_mm3": float(m.volume) * 1e9}})
        arr[f"v{i}"], arr[f"f{i}"], arr[f"s{i}"] = np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.int32), np.zeros(len(m.faces), np.int32)
    np.savez(tmp_path / "m.npz", **arr)
    return SimpleNamespace(out=tmp_path / "out", step=Path("bench.step"), parts=parts, spec={"links": [], "colors": {"0": "#ff0000"}},
                           meshes=lambda: np.load(tmp_path / "m.npz"), step_colors=lambda: {})


def test_export_asset_stands_on_the_floor_and_its_bin_is_open(tmp_path):
    pytest.importorskip("trimesh")
    import xml.etree.ElementTree as ET

    import yaml

    from model_crafter import asset

    m = _asset_model(tmp_path)
    m.out.mkdir()
    r = asset.export_asset(m, "my bench", kind="work_table", log=lambda s: None)
    d = Path(r["path"])
    assert d == m.out / "assets/my_bench" and r["how"] == {"box": 2, "boxes": 1} and r["shapes"] == 6 and r["small_left_out"] == 1 and not r["warnings"]
    root = ET.parse(d / "my_bench.urdf").getroot()
    assert len(root.findall("link")) == 1 and not root.findall("joint") and len(root.findall(".//collision")) == 6
    assert "1 0 0 1" in [c.get("rgba") for c in root.iter("color")] and all((d / x.get("filename")).is_file() for x in root.iter("mesh"))
    y = yaml.safe_load((d / "asset.yaml").read_text())
    assert y["kind"] == "work_table" and np.allclose(y["extent"]["min"], [-.5, -.3, 0]) and np.allclose(y["extent"]["max"], [.5, .3, .22])
    if r["above"]:
        assert r["above"]["off_mm"] < .5 and r["above"]["closed_pct"] == r["above"]["open_pct"] == 0
    # what was added by hand stays; turned: said
    y["sensors"], y["description"] = [{"kind": "ir_sensor", "beams": [[[0, -.3, .1], [0, .3, .1]]]}], "mine"
    (d / "asset.yaml").write_text(yaml.safe_dump(y))
    r = asset.export_asset(m, "my bench", turn_deg=90, log=lambda s: None)
    y = yaml.safe_load((d / "asset.yaml").read_text())
    assert r["replaced"] and r["size_m"] == [.6, 1.0, .22] and len(y["sensors"]) == 1 and y["description"] == "mine" and "check their beams" in r["warnings"][0]
    # a hull over the bin: seen by the check
    one = root.find("link")
    for c in one.findall("collision")[1:]:
        one.remove(c)
    b = one.find("collision")
    b.find("origin").set("xyz", "0 0 0.11")
    b.find("geometry/box").set("size", "1 0.6 0.22")
    ET.ElementTree(root).write(d / "closed.urdf")
    seen = asset.look_down(d / "closed.urdf")
    assert seen is None or seen["closed_pct"] > 50
    r = asset.export_asset(m, "part", parts=[0], collision="none", origin="cad", log=lambda s: None)
    assert r["shapes"] == 0 and r["parts"] == 1 and yaml.safe_load((Path(r["path"]) / "asset.yaml").read_text())["extent"]["min"][0] == 4.5


def test_a_machine_is_exported_with_its_joints(tmp_path):
    """The robot definition's links and joints in the asset, turned and put on the floor with it; what its yaml says of them stays."""
    pytest.importorskip("trimesh")
    import xml.etree.ElementTree as ET

    import yaml

    from model_crafter import asset

    m = _asset_model(tmp_path)
    m.out.mkdir()
    m.exact_mass = lambda log=print: {}
    m.spec["links"] = [{"name": "base", "parts": [0], "parent": None, "joint": None, "mass_kg": 10},
                       {"name": "bin", "parts": [1, 2], "parent": "base", "mass_kg": 2,
                        "joint": {"name": "lift", "type": "prismatic", "axis": [1, 0, 0], "origin_mm": [4800, 4850, 1010], "lower": 0, "upper": 500, "effort": 90, "velocity": 0.4}}]
    plain = asset.export_asset(m, "still", parts=[0, 1, 2], turn_deg=90, log=lambda s: None)
    r = asset.export_asset(m, "lift", turn_deg=90, joints=True, log=lambda s: None)
    d = Path(r["path"])
    root = ET.parse(d / "lift.urdf").getroot()
    j, nums = root.find("joint"), lambda s: [float(v) for v in s.split()]
    assert (r["links"], r["joints"], r["shapes"]) == (2, 1, plain["shapes"]) and r["above"] == plain["above"] and r["size_m"] == plain["size_m"]
    assert np.allclose(nums(j.find("axis").get("xyz")), [0, 1, 0]) and np.allclose(nums(j.find("origin").get("xyz")), [.15, -.2, .02], atol=1e-6)
    assert {k: float(v) for k, v in j.find("limit").attrib.items()} == {"lower": 0, "upper": .5, "effort": 90, "velocity": .4}
    i = root.findall("link")[1].find("inertial")
    assert float(i.find("mass").get("value")) == pytest.approx(2) and np.allclose(nums(i.find("origin").get("xyz"))[:2], [-.15, .2], atol=1e-6)   # (in the link's frame, turned)
    # each shape stands where the fixed asset has it
    at = lambda f, o: sorted(np.round(np.array(nums(c.find("origin").get("xyz"))) + (o if ln.get("name") == "bin" else 0), 5).tolist()  # noqa: E731
                             for ln in ET.parse(f).getroot().findall("link") for c in ln.findall("collision"))
    assert np.allclose(at(d / "lift.urdf", np.array([.15, -.2, .02])), at(Path(plain["path"]) / "still.urdf", 0), atol=1e-5)
    y = yaml.safe_load((d / "asset.yaml").read_text())
    assert y["actuators"] == [{"name": "lift", "joint": "lift"}]
    y.update(actuators=[{"name": "go", "joint": "lift", "positions": {"down": 0, "up": .5}}], surfaces=[{"link": "bin", "velocity": [.5, 0, 0]}], accel=2.0)
    (d / "asset.yaml").write_text(yaml.safe_dump(y))
    with pytest.raises(ValueError, match="with its joints"):
        asset.export_asset(m, "lift", log=lambda s: None)
    asset.export_asset(m, "lift", joints=True, log=lambda s: None)
    z = yaml.safe_load((d / "asset.yaml").read_text())
    assert all(z[k] == y[k] for k in ("actuators", "surfaces", "accel"))


def test_the_parts_that_collide_are_chosen(tmp_path):
    """Only the chosen parts collide, however small; the choice is the robot definition's, for the asset and the URDF."""
    pytest.importorskip("trimesh")
    import xml.etree.ElementTree as ET

    from model_crafter import asset
    from model_crafter.model import clean_collide

    m = _asset_model(tmp_path)
    m.out.mkdir()
    names = lambda r: [c.get("name") for c in ET.parse(Path(r["path"]) / f"{r['name']}.urdf").getroot().iter("collision")]  # noqa: E731
    asset.choose(m, [("bin*", "none"), ("SCREW", "cylinder")])
    r = asset.export_asset(m, "a", log=lambda s: None)
    assert names(r) == ["plate_0", "screw_0"] and r["how"] == {"box": 1, "cylinder": 1} and (r["left_out"], r["small_left_out"]) == (2, 0)
    assert not r["warnings"]   # (the bin does not collide because it was chosen so: nothing to warn of)
    assert len(list(ET.parse(Path(r["path"]) / "a.urdf").getroot().iter("visual"))) == 2   # (all of it still seen)
    # only the chosen ones, and changed: the bin as one box round it
    asset.choose(m, [("bin wall", "box"), ("screw", "none")], "none")
    r = asset.export_asset(m, "a", log=lambda s: None)
    assert names(r) == ["bin_wall_0"] and r["how"] == {"box": 1} and "a hollow may be closed" in r["warnings"][0]
    assert m.spec["collide"] == {"rest": "none", "parts": {"1": "none", "2": "box", "3": "none"}}
    assert clean_collide({"rest": "fit", "parts": {"1": "none", "9": "none", "x": "box", "2": "round"}}, {1, 2}) == {"parts": {"1": "none"}}
    for bad in (("wheel", "fit"), ("plate", "round")):
        with pytest.raises(ValueError, match=bad[0]):
            asset.choose(m, [bad])


def test_a_part_drawn_as_a_beam_is_a_sensor(tmp_path):
    pytest.importorskip("trimesh")
    import trimesh
    import yaml

    from model_crafter import asset

    m = _asset_model(tmp_path)
    m.out.mkdir()
    m.exact_mass = lambda log=print: {}
    arr = dict(np.load(tmp_path / "m.npz"))
    rods = [("eye", trimesh.creation.cylinder(.002, segment=[[4.6, 5.3, 1.1], [4.6, 4.7, 1.1]]))]
    rods += [(f"ray {k}", trimesh.creation.cylinder(.002, segment=[[5.2, 5.2 - .02 * k, 1.05], [5.2, 5.2 - .02 * k, 1.5]])) for k in range(16)]
    for n, s in rods:
        i = len(m.parts)
        m.parts.append({"id": i, "name": n, "kind": "part", "exact": {}})
        arr[f"v{i}"], arr[f"f{i}"] = np.asarray(s.vertices, np.float32), np.asarray(s.faces, np.int32)
    np.savez(tmp_path / "m2.npz", **arr)
    m.meshes = lambda: np.load(tmp_path / "m2.npz")
    asset.choose(m, [("eye", "beam"), ("ray *", "curtain")])
    r = asset.export_asset(m, "a", log=lambda s: None)
    f = Path(r["path"]) / "asset.yaml"
    y = yaml.safe_load(f.read_text())
    eye, gate = y["sensors"]
    assert r["size_m"] == [1.0, .6, .22] and r["beams"] == 17 and r["shapes"] == 6 and not r["warnings"]   # (no shape, not in its size)
    assert (eye["kind"], eye["name"], gate["kind"], gate["mount"], len(gate["beams"])) == ("ir_sensor", "eye", "laser_banner", "top", 16)
    assert np.allclose(eye["beams"], [[[-.4, -.3, .11], [-.4, .3, .11]]], atol=1e-4) and np.allclose(gate["beams"][0], [[.2, -.1, .51], [.2, -.1, .06]], atol=1e-4)
    # one by hand stays, and so does a name given to a part's; the part no longer a beam: its sensor gone
    eye["name"] = "entry"
    y["sensors"] = [{"kind": "ir_sensor", "beams": [[[0, 0, 0], [0, 1, 0]]]}, eye, gate]
    f.write_text(yaml.safe_dump(y))
    asset.choose(m, [("ray *", "none")])
    asset.export_asset(m, "a", log=lambda s: None)
    y = yaml.safe_load(f.read_text())
    assert [s.get("name") for s in y["sensors"]] == [None, "entry"]
    # a beam written by hand and then drawn is one sensor, by its name
    y["sensors"] = [{"kind": "ir_sensor", "name": "mine", "beams": eye["beams"]}]
    f.write_text(yaml.safe_dump(y))
    asset.export_asset(m, "a", log=lambda s: None)
    assert [(s["name"], s["part"]) for s in yaml.safe_load(f.read_text())["sensors"]] == [("mine", "eye")]
    asset.choose(m, [("plate", "beam")])
    with pytest.raises(ValueError, match="plate: not a beam"):
        asset.export_asset(m, "a", log=lambda s: None)


def test_a_surface_whose_parts_do_not_collide_is_said(tmp_path):
    pytest.importorskip("trimesh")
    import yaml

    from model_crafter import asset

    m = _asset_model(tmp_path)
    m.out.mkdir()
    m.exact_mass = lambda log=print: {}
    m.spec["links"] = [{"name": "base", "parts": [0], "parent": None, "joint": None}, {"name": "belt", "parts": [1, 2], "parent": "base",
                        "joint": {"name": "j", "type": "fixed", "axis": [0, 0, 1], "origin_mm": [4800, 4850, 1010]}}]
    d = Path(asset.export_asset(m, "b", joints=True, log=lambda s: None)["path"])
    y = yaml.safe_load((d / "asset.yaml").read_text())
    y["surfaces"] = [{"link": "belt", "velocity": [1, 0, 0]}]
    (d / "asset.yaml").write_text(yaml.safe_dump(y))
    asset.choose(m, [("bin*", "none")])
    assert any("nothing of that link collides" in w for w in asset.export_asset(m, "b", joints=True, log=lambda s: None)["warnings"])


def test_the_urdf_collides_with_the_chosen_parts_only(tmp_path):
    pytest.importorskip("trimesh")
    from model_crafter import urdf_builder as ub

    m = _asset_model(tmp_path)
    spec = {"name": "r", "links": [{"name": "base", "parts": [0, 1, 2, 3], "parent": None, "joint": None}]}
    go = lambda c, how="parts": ub.build({**spec, "collide": c}, m.meshes(), m.parts, tmp_path / "u", {}, collision=how)["links"][0]  # noqa: E731
    assert go({})["collision_pieces"] == 3 and go({"parts": {"0": "none", "3": "fit"}})["collision_pieces"] == 3
    a, b = go({"rest": "none", "parts": {"3": "fit"}}), go({"rest": "none"})
    assert (a["collision_pieces"], b["collision_pieces"]) == (1, 0) and a["mass_kg"] == b["mass_kg"] == go({})["mass_kg"]
    assert go({"parts": {"1": "none", "2": "none", "3": "none"}}, "hull")["collision_volume_ratio"] < 1.1


def test_an_asset_never_replaces_what_model_crafter_did_not_write(tmp_path):
    from model_crafter import asset

    m = _asset_model(tmp_path)
    m.out.mkdir()
    lib = tmp_path / "library"
    (lib / "work_table").mkdir(parents=True)
    (lib / "work_table/work_table.urdf").write_text("mine")
    (lib / "index.yaml").write_text("assets:\n- {name: polygon_belt, urdf: null}\n")
    for n in ("work_table", "polygon_belt"):
        with pytest.raises(ValueError, match="another name"):
            asset.export_asset(m, n, str(lib), log=lambda s: None)
    assert (lib / "work_table/work_table.urdf").read_text() == "mine"
    assert not asset.place(m, "../..", str(lib))["ok"] and asset.place(m, "../x", str(lib))["path"] == str(lib / "x")
    for to in ("relative", str(tmp_path / "no/such")):
        assert not asset.place(m, "a", to)["ok"]
    with pytest.raises(ValueError, match="up: z, y, x"):
        asset.export_asset(m, "a", up="w")


def test_the_page_makes_an_asset(tmp_path, monkeypatch):
    pytest.importorskip("OCP")
    import json
    from urllib.error import HTTPError

    c, ask, settled = _page(tmp_path, monkeypatch)
    try:
        settled()
        at = json.loads(ask("/api/asset?name=plate")[2])
        assert at["ok"] and at["path"] == str(c.model.out / "assets/plate") and at["job"]["state"] == "idle"
        ask("/api/asset", {"name": "plate", "category": "device"})
        settled()
        j = json.loads(ask("/api/asset?name=plate")[2])
        assert j["job"]["state"] == "done" and j["job"]["result"]["how"] == {"box": 1} and j["exists"]
        for bad in ({"name": ""}, {"name": "x", "parts": []}, {"name": "x", "to": "nowhere"}):
            with pytest.raises(HTTPError) as e:
                ask("/api/asset", bad)
            assert e.value.code == 400
        assert not c.busy
    finally:
        c.ui.stop()


def test_the_builders_options_are_kept_with_the_robot(tmp_path, monkeypatch):
    """Create URDF's, Export to Studio's and Export Asset's settings are in robot.json: read back, and used again by the command line."""
    pytest.importorskip("OCP")
    import json

    from model_crafter import __main__ as cli
    from model_crafter import asset
    from model_crafter import export as ex
    from model_crafter.model import Model

    ws = tmp_path / "ws"
    ws.mkdir()
    monkeypatch.setenv("STUDIO_EXAMPLES", str(ws))
    c, ask, settled = _page(tmp_path, monkeypatch)
    machine = {"surfaces": [{"link": "arm", "velocity": [0.5, 0, 0]}]}
    kept = {"name": "bench", "to": str(ws / "lib"), "category": "device", "description": "a bench", "up": "y", "turn_deg": 90.0, "origin": "cad", "detail": "fine",
            "joints": False, "parts": [1], "machine": machine}
    try:
        settled()
        spec = json.loads(ask("/api/state")[2])["spec"]
        spec["build"] = {"engine": "own", "to_studio": True, "studio": "arm_made", "workspace": str(ws), "nonsense": 1}
        spec["asset"] = {**kept, "nonsense": 1, "kind": "a spaceship", "parts": [1, 99]}
        got = json.loads(ask("/api/spec", {"spec": spec})[2])["spec"]
        assert got["asset"] == kept and got["build"] == {"engine": "own", "to_studio": True, "studio": "arm_made", "workspace": str(ws)}
        assert json.loads(c.model.spec_file.read_text())["asset"] == kept
        step = c.model.step
    finally:
        c.ui.stop()
    m = Model(step, tmp_path / "out")
    m.load(log=lambda s: None)
    assert m.spec["asset"] == kept and m.spec["build"]["studio"] == "arm_made"
    # as it goes to others: no folder of this machine
    ex._copy_spec(m.spec_file.read_text(), tmp_path / "copy.json")
    copy = json.loads((tmp_path / "copy.json").read_text())
    assert copy["asset"]["to"] == "$STUDIO_EXAMPLES/lib" and copy["build"]["workspace"] == "$STUDIO_EXAMPLES"
    # without the page: what is kept is used, what is given is used and kept
    made, was = [], asset.export_asset
    monkeypatch.setattr(asset, "export_asset", lambda model, name, to, **o: made.append((name, to, {k: v for k, v in o.items() if k != "log"})) or was(model, name, to, **o))
    (tmp_path / "copy.json").rename(step.with_suffix(".robot.json"))   # (beside the STEP: found by itself in a new folder)
    assert cli.main(["asset", str(step), "--out", str(tmp_path / "new"), "--turn", "0", "--description", "mine"]) == 0
    name, to, o = made[0]
    assert (name, to) == ("bench", "$STUDIO_EXAMPLES/lib") and o == {k: v for k, v in {**kept, "description": "mine"}.items() if k not in ("name", "to", "turn_deg")}
    assert (ws / "lib/bench/bench.urdf").is_file()
    s = json.loads((tmp_path / "new/robot.json").read_text())["asset"]
    assert s["description"] == "mine" and "turn_deg" not in s and s["parts"] == [1]
    assert cli.main(["asset", str(step), "--out", str(tmp_path / "new"), "--all-parts", "--to", ""]) == 0
    assert "parts" not in made[1][2] and (tmp_path / "new/assets/bench").is_dir()


def test_build_writes_the_kept_studio_project_only_when_asked(tmp_path, monkeypatch, capsys):
    import json

    from model_crafter import __main__ as cli
    from model_crafter import export as ex
    from model_crafter import model

    out, seen = tmp_path / "out", []
    out.mkdir()
    (tmp_path / "a.step").write_text("x")
    spec = {"name": "arm", "links": [{"name": "b", "parts": []}], "build": {"studio": "kept", "to_studio": True, "engine": "own"}}
    (out / "robot.json").write_text(json.dumps(spec))
    monkeypatch.setattr(model.Model, "load", lambda self, log=print: self.load_spec())
    monkeypatch.setattr(model.Model, "exact_mass", lambda self, log=print: None)

    def export(m, *a, studio=None, workspace=None, **k):
        seen.append((studio, workspace))
        return {"validation": {"ok": True}, "urdf": "u", "mass_kg": 1, **({"studio": {"path": studio}} if studio else {})}

    monkeypatch.setattr(ex, "export", export)
    go = lambda *a: cli.main(["build", str(tmp_path / "a.step"), "--out", str(out), *a])   # noqa: E731
    go()
    assert seen[-1][0] is None and "kept, is written with --studio" in capsys.readouterr().out
    go("--studio")
    assert seen[-1] == ("kept", None)
    go("--studio", "other", "--workspace", str(tmp_path))
    go("--studio")   # (what was given is kept)
    assert seen[-1] == ("other", str(tmp_path)) == seen[-2]
    with pytest.raises(SystemExit):
        go("--workspace", str(tmp_path))


def test_a_machines_asset_yaml_starts_with_what_the_robots_file_says(tmp_path):
    from pathlib import Path

    import yaml

    from model_crafter import asset

    m = _asset_model(tmp_path)
    m.out.mkdir()
    m.exact_mass = lambda log=print: {}
    m.spec["links"] = [{"name": "base", "parts": [0], "parent": None}, {"name": "tray", "parts": [1, 2], "parent": "base", "joint": {
        "name": "lift", "type": "prismatic", "axis": [0, 0, 1], "origin_mm": [0, 0, 0], "lower": 0, "upper": 100, "effort": 10, "velocity": 1}}]
    mach = {"surfaces": [{"link": "tray", "velocity": [1, 0, 0]}], "actuators": [{"name": "up", "joint": "lift", "positions": {"high": 0.1}}], "accel": 2.0}
    r = asset.export_asset(m, "a", joints=True, machine=mach, log=lambda s: None)
    f = Path(r["path"]) / "asset.yaml"
    y = yaml.safe_load(f.read_text())
    assert {k: y[k] for k in mach} == mach
    y["accel"] = 5.0   # (written by hand: stays)
    f.write_text(yaml.safe_dump(y))
    asset.export_asset(m, "a", joints=True, machine=mach, log=lambda s: None)
    assert yaml.safe_load(f.read_text())["accel"] == 5.0


def test_the_example_machines_open_with_their_settings():
    """examples/machines: each STEP's robot.json has its parts' identity, its asset builder's settings, and no path of this machine."""
    import json
    from pathlib import Path

    steps = sorted((Path(__file__).resolve().parents[1] / "examples/machines").glob("*.step"))
    assert len(steps) == 8
    for f in steps:
        s = json.loads(f.with_suffix(".robot.json").read_text(encoding="utf-8"))
        assert s["asset"]["name"] == f.stem and s["asset"]["joints"] and s["asset"]["description"] and "to" not in s["asset"] and s["source"]["file"] == f.name
        assert {str(i) for L in s["links"] for i in L["parts"]} == set(s["refs"])
        moving = {L["joint"]["name"] for L in s["links"] if L["joint"] and L["joint"]["type"] != "fixed"}
        assert moving == {j for a in s["asset"].get("machine", {}).get("actuators", []) for j in a.get("joints", [a.get("joint")])}
