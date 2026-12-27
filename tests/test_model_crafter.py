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
