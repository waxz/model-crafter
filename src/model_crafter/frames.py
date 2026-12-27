"""Each link's frame (its x, y, z directions) and the end effector, written into a URDF made by either engine.

    R = frame_matrix(L.get("frame"), L.get("joint"))       the link's axes in the CAD's, as columns (x, y, z)
    tip = reframe(urdf, spec, names)                       the URDF rewritten in place -> the tip's URDF link name

A link's frame in the spec: {"z": [3], "x": [3]} (directions in the CAD's axes, as built; y = z × x; x is made square to z), or
{"z": "joint", ...} (z along the link's joint axis), or None: the base's frame (the robot's; the base's own None: the CAD's axes, x, y,
z of the STEP), so with no frames set every link is parallel to the robot's frame as built. Its origin stays where it is: the
joint's point (the root's: the spec's origin_mm). The base link's frame is the robot's own: a base frame with x along the CAD's -x
turns the whole robot to face +x in the URDF.

The spec's end effector: {"link": name | None (the end of the longest chain), "point_mm": [3] | None (the link's origin), "frame":
like a link's (None: the link's)}. With a point or a frame of its own, a fixed link "tcp" is added on the tip link and is the tip.

reframe works on the URDF only (at q = 0, the pose as built): every link gets the frame of its robot link (the URDF's extra links,
SolidCraft's one link per part placement, take the frame of the robot link they are fixed to); joint origins, joint axes, visuals,
collisions and inertias are written again in the new frames, so the robot itself does not move or change: the joint axes keep their
directions in space, the masses their places.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

AXES = {"+x": [1, 0, 0], "-x": [-1, 0, 0], "+y": [0, 1, 0], "-y": [0, -1, 0], "+z": [0, 0, 1], "-z": [0, 0, -1]}


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < 1e-9:
        raise ValueError("a frame direction needs three numbers, not all zero")
    return v / n


def _dir(v, joint) -> np.ndarray:
    if isinstance(v, str):
        if v in ("joint", "-joint"):
            if not joint or not joint.get("axis"):
                raise ValueError("a frame along the joint axis needs a joint")
            return _unit(joint["axis"]) * (-1 if v.startswith("-") else 1)
        if v in AXES:
            return np.asarray(AXES[v], float)
        raise ValueError(f"a frame direction: x, y, z (as +x, -y…), joint, -joint or three numbers, not {v!r}")
    return _unit(v)


def frame_matrix(frame, joint=None) -> np.ndarray:
    """The frame's axes in the CAD's, as the columns of a rotation (identity: the CAD's axes)."""
    if not frame:
        return np.eye(3)
    z = _dir(frame.get("z") or "+z", joint)
    x = _dir(frame.get("x"), joint) if frame.get("x") is not None else None
    if x is None or abs(float(np.dot(x, z))) > 0.999:   # (no x, or x along z: the CAD axis most square to z)
        cands = [np.asarray(v, float) for v in ([1, 0, 0], [0, 1, 0], [0, 0, 1])]
        x = min(cands, key=lambda c: abs(float(np.dot(c, z))))
        if frame.get("x") is not None:
            raise ValueError("a frame's x and z must not be along each other")
    x = _unit(x - np.dot(x, z) * z)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


# ---------------------------------------------------------------- poses
def _rpy_matrix(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _matrix_rpy(R) -> list[float]:
    sp = -R[2, 0]
    if abs(sp) < 1 - 1e-9:
        return [math.atan2(R[2, 1], R[2, 2]), math.asin(sp), math.atan2(R[1, 0], R[0, 0])]
    # (pitch ±90°: roll and yaw on one axis, put on the yaw)
    return [0.0, math.copysign(math.pi / 2, sp), math.atan2(-R[0, 1], R[1, 1])]


def _floats(s, n=3) -> list[float]:
    v = [float(x) for x in (s or "").split()]
    return v if len(v) == n else [0.0] * n


def _pose(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, :3] = _rpy_matrix(_floats(o.get("rpy")))
        T[:3, 3] = _floats(o.get("xyz"))
    return T


def _num(x: float) -> str:
    x = 0.0 if abs(x) < 1e-12 else x
    return f"{x:.9g}"


def _set_pose(el, T) -> None:
    o = el.find("origin")
    if o is None:
        o = ET.Element("origin")
        el.insert(0, o)
    o.set("xyz", " ".join(_num(v) for v in T[:3, 3]))
    o.set("rpy", " ".join(_num(v) for v in _matrix_rpy(T[:3, :3])))


def _inv(T) -> np.ndarray:
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


# ---------------------------------------------------------------- the URDF rewritten
def chain_end(spec: dict) -> str:
    """The end of the longest chain of the spec's links."""
    par = {L["name"]: L.get("parent") for L in spec["links"]}

    def depth(n):
        d = 0
        while par.get(n) and d < 1000:
            n, d = par[n], d + 1
        return d

    return max(par, key=depth)


def reframe(urdf: Path, spec: dict, names: dict) -> str:
    """The URDF rewritten in the spec's link frames, with the end effector; names: {spec link name: URDF link name}. -> the tip."""
    tree = ET.parse(urdf)
    root = tree.getroot()
    links = {L.get("name"): L for L in root.findall("link")}
    joints = root.findall("joint")
    parent = {j.find("child").get("link"): j for j in joints}
    T_old: dict = {}

    def pose(n, depth=0):
        if n not in T_old:
            j = parent.get(n)
            T_old[n] = np.eye(4) if j is None or depth > 1000 else pose(j.find("parent").get("link"), depth + 1) @ _pose(j)
        return T_old[n]

    for n in links:
        pose(n)
    by_urdf = {v: k for k, v in names.items()}
    spec_links = {L["name"]: L for L in spec["links"]}
    base = next((L["name"] for L in spec["links"] if not L.get("parent")), spec["links"][0]["name"])
    R_base = frame_matrix(spec_links[base].get("frame"))
    R_spec = {k: frame_matrix(L["frame"], L.get("joint")) if L.get("frame") else R_base for k, L in spec_links.items()}   # (none: the base's)

    def robot_link(n):   # the spec link a URDF link belongs to: itself, or the one it is fixed under (above the base: the base)
        d = 0
        while n not in by_urdf and n in parent and d < 1000:
            n, d = parent[n].find("parent").get("link"), d + 1
        return by_urdf.get(n, base)

    T_new = {}
    for n, T in T_old.items():
        Tn = np.eye(4)
        Tn[:3, :3] = R_spec[robot_link(n)]
        Tn[:3, 3] = T[:3, 3]
        T_new[n] = Tn

    for n, el in links.items():
        D = _inv(T_new[n]) @ T_old[n]   # old link frame -> new
        for tag in ("visual", "collision"):
            for e in el.findall(tag):
                _set_pose(e, D @ _pose(e))
        ine = el.find("inertial")
        if ine is not None:
            Ti = D @ _pose(ine)
            it = ine.find("inertia")
            if it is not None:
                g = {k: float(it.get(k, 0)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
                I = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]], [g["ixz"], g["iyz"], g["izz"]]])
                I = Ti[:3, :3] @ I @ Ti[:3, :3].T   # (the inertia turned into the link's frame: the inertial origin's rpy 0)
                for k, (a, b) in {"ixx": (0, 0), "ixy": (0, 1), "ixz": (0, 2), "iyy": (1, 1), "iyz": (1, 2), "izz": (2, 2)}.items():
                    it.set(k, _num(I[a, b]))
            Ti[:3, :3] = np.eye(3)
            _set_pose(ine, Ti)
    for j in joints:
        p, c = j.find("parent").get("link"), j.find("child").get("link")
        _set_pose(j, _inv(T_new[p]) @ T_new[c])
        ax = j.find("axis")
        if ax is not None:
            a = T_new[c][:3, :3].T @ T_old[c][:3, :3] @ np.asarray(_floats(ax.get("xyz")), float)
            ax.set("xyz", " ".join(_num(round(v, 9)) for v in a))

    # the end effector
    ee = spec.get("tip") or {}
    tip_spec = ee.get("link") if ee.get("link") in spec_links else chain_end(spec)
    tip = names.get(tip_spec, tip_spec)
    if tip in links and (ee.get("point_mm") is not None or ee.get("frame")):
        L = spec_links[tip_spec]
        at = np.asarray((L["joint"] or {}).get("origin_mm") if L.get("parent") else (spec.get("origin_mm") or [0, 0, 0]), float)
        pt = np.asarray(ee.get("point_mm") if ee.get("point_mm") is not None else at, float)
        R_tip = R_spec[tip_spec]
        T = np.eye(4)
        T[:3, :3] = R_tip.T @ (frame_matrix(ee.get("frame")) if ee.get("frame") else R_tip)
        T[:3, 3] = R_tip.T @ (pt - at) * 1e-3
        for old in [x for x in root.findall("joint") if x.get("name") == "tcp_joint"] + [x for x in root.findall("link") if x.get("name") == "tcp"]:
            root.remove(old)
        ET.SubElement(root, "link", name="tcp")
        je = ET.SubElement(root, "joint", name="tcp_joint", type="fixed")
        ET.SubElement(je, "parent", link=tip)
        ET.SubElement(je, "child", link="tcp")
        _set_pose(je, T)
        tip = "tcp"
    ET.indent(root)
    tree.write(urdf, encoding="unicode", xml_declaration=True)
    return tip


# ---------------------------------------------------------------- one URDF link a robot link
def merge_fixed(urdf: Path, keep: set, base: str, collision: str = "parts") -> dict:
    """The links not in `keep` folded into the kept link they are fixed under (above the base: into the base, which becomes the root):
    their visuals and collisions moved over, their masses and inertias added (about the joint centre of mass). SolidCraft writes one
    URDF link a part placement; a viewer moves one node a link at every frame (viser's URDF: every joint), so 113 links cost ten times
    what 8 do. collision "parts": each collision mesh becomes its convex hull (MuJoCo and Isaac Sim collide a mesh as its hull anyway;
    the full mesh is a second copy of the visual for nothing); "hull": one hull a link (the fewest contacts); "keep": as they are.
    -> {links before, links after, hulls}"""
    if collision not in ("parts", "hull", "keep"):
        raise ValueError("collision: parts | hull | keep")
    tree = ET.parse(urdf)
    root = tree.getroot()
    links = {L.get("name"): L for L in root.findall("link")}
    joints = root.findall("joint")
    parent = {j.find("child").get("link"): j for j in joints}
    if base not in links:
        raise ValueError(f"no link {base} in the URDF")
    T: dict = {}

    def pose(n, depth=0):
        if n not in T:
            j = parent.get(n)
            T[n] = np.eye(4) if j is None or depth > 1000 else pose(j.find("parent").get("link"), depth + 1) @ _pose(j)
        return T[n]

    def target(n):
        d, m = 0, n
        while m not in keep and m in parent and d < 1000:
            m, d = parent[m].find("parent").get("link"), d + 1
        return m if m in keep else base

    for n in links:
        pose(n)
    before = len(links)
    keep = set(keep) | {base}
    mass: dict = {}   # kept link -> [(m, com in its frame, inertia about com in its frame)]

    def inertial(n, rel):
        ine = links[n].find("inertial")
        if ine is None:
            return None
        m = float(ine.find("mass").get("value", 0)) if ine.find("mass") is not None else 0.0
        Ti = rel @ _pose(ine)
        it = ine.find("inertia")
        g = {k: float(it.get(k, 0)) if it is not None else 0.0 for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        I = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]], [g["ixz"], g["iyz"], g["izz"]]])
        return m, Ti[:3, 3], Ti[:3, :3] @ I @ Ti[:3, :3].T

    for n in links:
        t = n if n in keep else target(n)
        rel = _inv(T[t]) @ T[n]
        x = inertial(n, rel)
        if x and x[0] > 0:
            mass.setdefault(t, []).append(x)
        if n in keep:
            continue
        for tag in ("visual", "collision"):
            for e in links[n].findall(tag):
                _set_pose(e, rel @ _pose(e))
                links[t].append(e)
    for j in joints:   # a kept link under a link folded away: its joint now on the kept one
        c = j.find("child").get("link")
        if c in keep and j.find("parent").get("link") not in keep and c != base:
            t = target(j.find("parent").get("link"))
            _set_pose(j, _inv(T[t]) @ T[c])
            j.find("parent").set("link", t)
    for j in joints:
        if j.find("child").get("link") not in keep or j.find("child").get("link") == base:
            root.remove(j)
    for n in list(links):
        if n not in keep:
            root.remove(links[n])
    for t, parts in mass.items():   # the masses added about their joint centre of mass
        el = links[t]
        for old in el.findall("inertial"):
            el.remove(old)
        M = sum(m for m, _, _ in parts)
        c = sum(m * p for m, p, _ in parts) / M
        I = np.zeros((3, 3))
        for m, p, Ic in parts:
            d = p - c
            I += Ic + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        ine = ET.Element("inertial")
        ET.SubElement(ine, "origin", xyz=" ".join(_num(v) for v in c), rpy="0 0 0")
        ET.SubElement(ine, "mass", value=_num(M))
        ET.SubElement(ine, "inertia", **{k: _num(I[a, b]) for k, (a, b) in
                                         {"ixx": (0, 0), "ixy": (0, 1), "ixz": (0, 2), "iyy": (1, 1), "iyz": (1, 2), "izz": (2, 2)}.items()})
        el.insert(0, ine)
    n_hull = 0
    if collision == "hull":   # one hull of all a link's collision meshes
        import trimesh

        for L in root.findall("link"):
            cols = [c for c in L.findall("collision") if c.find("geometry/mesh") is not None]
            pts = []
            for c in cols:
                m = c.find("geometry/mesh")
                try:
                    mesh = trimesh.load(urdf.parent / m.get("filename"), force="mesh")
                except Exception:  # noqa: BLE001
                    continue
                if m.get("scale"):
                    mesh.apply_scale([float(v) for v in m.get("scale").split()])
                mesh.apply_transform(_pose(c))
                pts.append(np.asarray(mesh.convex_hull.vertices))
            if not pts:
                continue
            for c in cols:
                L.remove(c)
            fn = f"hull_{L.get('name')}.stl"
            trimesh.PointCloud(np.vstack(pts)).convex_hull.export(urdf.parent / fn)
            c = ET.SubElement(L, "collision")
            ET.SubElement(c, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(c, "geometry"), "mesh", filename=fn)
            n_hull += 1
    elif collision == "parts":
        import trimesh

        made: dict = {}
        for col in root.iter("collision"):
            m = col.find("geometry/mesh")
            if m is None:
                continue
            f = m.get("filename")
            if f not in made:
                src = (urdf.parent / f)
                dst = src.with_name("hull_" + src.name)
                try:
                    mesh = trimesh.load(src, force="mesh")
                    if m.get("scale"):
                        mesh.apply_scale([float(v) for v in m.get("scale").split()])
                    mesh.convex_hull.export(dst)
                    made[f] = str(Path(f).with_name(dst.name))
                    n_hull += 1
                except Exception:  # noqa: BLE001  (a mesh trimesh cannot read: kept as it was)
                    made[f] = None
            if made[f]:
                m.set("filename", made[f])
                m.attrib.pop("scale", None)
    ET.indent(root)
    tree.write(urdf, encoding="unicode", xml_declaration=True)
    return {"links_before": before, "links": len(root.findall("link")), "hulls": n_hull}


# ---------------------------------------------------------------- lighter visuals
DETAIL = {"full": None, "fine": 60000, "normal": 25000, "coarse": 8000}   # visual faces a link (None: the meshes as they are)


def _decimate(mesh, faces: int):
    """The mesh cut down to about `faces` triangles (VTK's quadric decimation; the volume kept)."""
    if len(mesh.faces) <= faces:
        return mesh
    import trimesh
    import vtk
    from vtk.util import numpy_support as ns

    pts = vtk.vtkPoints()
    pts.SetData(ns.numpy_to_vtk(np.ascontiguousarray(mesh.vertices, float), deep=True))
    cells = np.hstack([np.full((len(mesh.faces), 1), 3), mesh.faces]).astype(np.int64).ravel()
    ca = vtk.vtkCellArray()
    ca.SetCells(len(mesh.faces), ns.numpy_to_vtkIdTypeArray(cells, deep=True))
    poly = vtk.vtkPolyData()
    poly.SetPoints(pts)
    poly.SetPolys(ca)
    dec = vtk.vtkQuadricDecimation()
    dec.SetInputData(poly)
    dec.SetTargetReduction(1.0 - faces / len(mesh.faces))
    dec.VolumePreservationOn()
    dec.Update()
    out = dec.GetOutput()
    v = ns.vtk_to_numpy(out.GetPoints().GetData())
    f = ns.vtk_to_numpy(out.GetPolys().GetData()).reshape(-1, 4)[:, 1:]
    return trimesh.Trimesh(v, f, process=False)


def simplify_visuals(urdf: Path, detail: str = "normal") -> dict:
    """Each link's visual meshes joined, one a colour, and cut down to the detail's faces a link (shared out by size); the mesh files
    no longer used deleted. Simulators and the studio's view draw and send every triangle: CAD meshes are far finer than a view needs.
    -> {faces before, faces after, files}"""
    budget = DETAIL.get(detail, DETAIL["normal"])
    if detail not in DETAIL:
        raise ValueError(f"visual detail: {', '.join(DETAIL)}")
    import trimesh

    tree = ET.parse(urdf)
    root = tree.getroot()
    used_before = {m.get("filename") for m in root.iter("mesh")}
    f0 = f1 = 0
    out_dir = urdf.parent / "visual"
    if budget is not None:
        out_dir.mkdir(exist_ok=True)
        for old in out_dir.glob("*.stl"):
            old.unlink()
    for L in root.findall("link"):
        groups: dict = {}
        for v in L.findall("visual"):
            m = v.find("geometry/mesh")
            if m is None:
                continue
            mat = v.find("material")
            col = mat.find("color") if mat is not None else None
            key = col.get("rgba") if col is not None else (mat.get("name") if mat is not None else "")
            try:
                mesh = trimesh.load(urdf.parent / m.get("filename"), force="mesh")
            except Exception:  # noqa: BLE001  (a mesh trimesh cannot read: left as it is)
                continue
            if m.get("scale"):
                mesh.apply_scale([float(x) for x in m.get("scale").split()])
            mesh.apply_transform(_pose(v))
            groups.setdefault(key, {"meshes": [], "visuals": [], "material": mat})
            groups[key]["meshes"].append(mesh)
            groups[key]["visuals"].append(v)
        n = sum(len(x.faces) for g in groups.values() for x in g["meshes"])
        f0 += n
        if budget is None or not groups:
            f1 += n
            continue
        for k, (key, g) in enumerate(groups.items()):
            mesh = trimesh.util.concatenate(g["meshes"])
            share = max(200, int(budget * len(mesh.faces) / max(n, 1)))
            mesh = _decimate(mesh, share)
            f1 += len(mesh.faces)
            fn = f"visual/{L.get('name')}_{k}.stl"
            mesh.export(urdf.parent / fn)
            for v in g["visuals"]:
                L.remove(v)
            v = ET.SubElement(L, "visual")
            ET.SubElement(v, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(v, "geometry"), "mesh", filename=fn)
            if g["material"] is not None:
                mat = ET.SubElement(v, "material", name=g["material"].get("name") or f"m{k}")
                for c in g["material"]:
                    mat.append(c)
    used = {m.get("filename") for m in root.iter("mesh")}
    gone = 0
    for f in used_before - used:   # (only the files this URDF named and names no more)
        p = urdf.parent / f
        if p.is_file() and p.resolve().is_relative_to(urdf.parent.resolve()):
            p.unlink()
            gone += 1
    ET.indent(root)
    tree.write(urdf, encoding="unicode", xml_declaration=True)
    return {"faces_before": f0, "faces": f1, "files_removed": gone}
