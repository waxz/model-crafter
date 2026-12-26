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
