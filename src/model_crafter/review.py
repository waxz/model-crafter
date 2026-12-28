"""The robot reviewed: what is wrong or doubtful in its definition (before the URDF) and in a URDF made from it (after), each finding
with the step it belongs to and how to fix it.

    review_spec(model, spec, link_mass, axes) -> [finding]      the links, joints, frames and tip, masses
    review_urdf(urdf, spec) -> [finding]                        what a simulator and the studio's view will feel: links, faces, the tip
    compare(urdf, ref) -> {rows, findings, ...}                 against a reference URDF (the vendor's): joints, axis senses, masses

A finding: {level: "fail" | "warn" | "info", step: links | joints | frames | mass | urdf, title, detail, fix: {do, ...}}
(fix.do: link, joint, mass, frame, select, urdf: what the page opens for it). "fail": the robot is wrong (a simulator would be fed
nonsense); "warn": most likely wrong (an aluminium motor, the robot facing backwards); "info": worth a look.

Why these: the reBot from its vendor's STEP had them all (2026-12-27): the robot facing CAD -x (ROS expects +x), four joints turning
the other way from the vendor's URDF, 7.34 kg where the vendor's says 4.93 (printed parts and motors weighed as solid aluminium:
a vendor's STEP is simplified), SolidCraft's 114 URDF links (the studio's view 10x slower), the tip on a cable clip.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from model_crafter.reference import need_ref

DENSITY_RANGE = (300.0, 8000.0)    # kg/m^3: a link's mass over its parts' volume outside this is suspect
VISUAL_FACES_MAX = 400_000         # all the visual meshes: more and the studio's view and Isaac Sim slow down
URDF_LINKS_MAX = 40                # more URDF links than this: a link a part (the viewer moves one node a joint, every frame)
ON_BORE_COS, ON_BORE_MM = math.cos(math.pi / 90), 1.5   # a joint on a detected axis: within 2° and 1.5 mm (the page's test)


def _f(level, step, title, detail, **fix) -> dict:
    return {"level": level, "step": step, "title": title, "detail": detail, "fix": fix or None}


def on_bore(a: dict, axis, origin) -> bool:
    u = np.asarray(axis, float)
    n = np.linalg.norm(u)
    if n < 1e-9:
        return False
    u = u / n
    v = np.asarray(a["axis"], float)
    if abs(float(u @ v)) < ON_BORE_COS:
        return False
    d = np.asarray(origin, float) - np.asarray(a["origin_mm"], float)
    return float(np.linalg.norm(d - (d @ v) * v)) < ON_BORE_MM


DIRS = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0)}


def facing(spec: dict) -> dict | None:
    """Where the arm reaches as built, in the robot's frame (the base's): from the base's origin to the tip's point (or the last
    joint's), on the floor. -> {angle_deg, cad: the CAD direction it reaches along, frame: the base frame that turns it to +x} or None
    (too short to say)."""
    from model_crafter.frames import chain_end, frame_matrix

    links = {L["name"]: L for L in spec["links"]}
    tip = spec.get("tip") or {}
    end = links.get(tip.get("link") or chain_end(spec))
    if not end or not end.get("parent"):
        return None
    p = np.asarray(tip.get("point_mm") if tip.get("point_mm") is not None else (end.get("joint") or {}).get("origin_mm") or [0, 0, 0], float)
    d = p - np.asarray(spec.get("origin_mm") or [0, 0, 0], float)
    d[2] = 0.0
    if np.linalg.norm(d) < 20.0:
        return None
    base = next((L for L in spec["links"] if not L.get("parent")), spec["links"][0])
    try:
        R = frame_matrix(base.get("frame"))
    except ValueError:
        return None
    r = R.T @ d
    ang = math.degrees(math.atan2(r[1], r[0]))
    cad = max(DIRS, key=lambda k: float(np.dot(DIRS[k], d / np.linalg.norm(d))))
    return {"angle_deg": round(ang, 1), "cad": cad, "frame": {"z": "+z", "x": cad}}


def review_spec(model, spec: dict, link_mass: dict | None = None, axes: list | None = None) -> list:
    """The definition reviewed. link_mass {link: (kg, com m)} (the page's masses: the parts' own materials and masses); axes: the
    detected bores and shafts (model.axes)."""
    from model_crafter.frames import chain_end, frame_matrix
    from model_crafter.model import part_category

    out = []
    links = spec["links"]
    names = [L["name"] for L in links]
    # ---- links
    empty = [L["name"] for L in links if not L["parts"]]
    if len(links) < 2:
        out.append(_f("fail", "links", "no robot yet", "a robot needs a base and at least one link on a joint", do="links"))
    for n in empty:
        out.append(_f("fail", "links", f"{n} has no parts", "a link with no parts has no mass and no shape: add its parts or delete it", do="link", link=n))
    inlink = {i for L in links for i in L["parts"]}
    loose = [p for p in model.parts if p.get("kind") != "small" and p["id"] not in inlink]
    if loose and len(links) >= 2:
        out.append(_f("warn", "links", f"{len(loose)} structural parts in no link",
                      "their mass is missing from the robot: " + ", ".join(sorted({p["name"] for p in loose})[:6]) + ("…" if len(loose) > 6 else ""),
                      do="select", ids=[p["id"] for p in loose]))
    small = [p for p in model.parts if p.get("kind") == "small" and p["id"] not in inlink]
    if small:
        vol = sum(float(p.get("vol_cm3") or 0) for p in small)
        out.append(_f("info", "mass", f"{len(small)} screws and nuts left out",
                      f"about {vol * 7.85e-3:.2f} kg in steel ({vol:.1f} cm³) missing from the links' masses", do="select", ids=[p["id"] for p in small]))
    # ---- joints
    joints = [L for L in links if L.get("parent") and L.get("joint") and L["joint"].get("type") != "fixed"]
    for L in links:
        if L.get("parent") and L["parent"] not in names:
            out.append(_f("fail", "joints", f"{L['name']} hangs on {L['parent']}, which is not a link", "choose its parent", do="link", link=L["name"]))
    for L in joints:
        J = L["joint"]
        if axes is not None and J.get("type") != "prismatic" and not any(on_bore(a, J["axis"], J["origin_mm"]) for a in axes):
            out.append(_f("warn", "joints", f"{J['name']} is on no bore or shaft",
                          f"its axis {tuple(round(x, 3) for x in J['axis'])} through {tuple(round(x, 1) for x in J['origin_mm'])} mm meets no detected axis "
                          f"of the parts: pick its bore (Joint → Pick an axis in the 3D view)", do="joint", link=L["name"]))
        if J.get("type") == "revolute" and abs(float(J.get("lower", 0)) + 180) < 1e-6 and abs(float(J.get("upper", 0)) - 180) < 1e-6:
            out.append(_f("info", "joints", f"{J['name']}: default limits ±180°", "set its real range (the drive's or the hard stops')", do="joint", link=L["name"]))
    if joints and len({(float(L["joint"].get("effort") or 0), float(L["joint"].get("velocity") or 0)) for L in joints}) == 1 \
            and float(joints[0]["joint"].get("effort") or 0) == 10.0:
        out.append(_f("info", "joints", "every joint has the default drive (10 N·m, 3 rad/s)",
                      "set each joint's effort and speed from its motor's datasheet: the gains and the load check use them", do="joint", link=joints[0]["name"]))
    # holding torque against the effort, as built (the joint simulator's sum)
    if link_mass and joints:
        try:
            from model_crafter.sim import JointSim

            sim = JointSim(spec, link_mass)
            sim.loads(sim.poses())
            for j in sim.joints:
                if j["effort"] > 0 and abs(j["load"]) > j["effort"]:
                    L = next(x for x in links if x["name"] == j["link"])
                    out.append(_f("fail", "joints", f"{j['name']} cannot hold the arm as built",
                                  f"gravity needs {abs(j['load']):.2f} of its {j['effort']:g} {'N' if j['type'] == 'prismatic' else 'N·m'}: raise its effort, "
                                  "or check the masses", do="joint", link=L["name"]))
        except Exception:  # noqa: BLE001  (a chain the simulator cannot take: the URDF checks say why)
            pass
    # ---- frames and the tip
    for L in links:
        try:
            frame_matrix(L.get("frame"), L.get("joint"))
        except ValueError as e:
            out.append(_f("fail", "frames", f"{L['name']}'s frame is not a frame", str(e), do="link", link=L["name"]))
    if len(links) >= 2:
        fc = facing(spec)
        if fc and abs(fc["angle_deg"]) > 45:
            out.append(_f("warn", "frames", f"the robot faces CAD {fc['cad']}, not its +x",
                          f"as built it reaches {fc['angle_deg']:+.0f}° from the robot's x; ROS and the studio expect x forward: "
                          f"set the base's frame x along CAD {fc['cad']} (Link {links[0]['name']} → Frame)", do="frame", link=links[0]["name"], frame=fc["frame"]))
        tip = spec.get("tip") or {}
        end = tip.get("link") or chain_end(spec)
        if tip.get("point_mm") is None:
            out.append(_f("info", "frames", f"the tool frame is at {end}'s joint", "no tool point: teleop and tasks move the last joint's axis, not the "
                          "fingertips; set one (Link → End effector → Middle of the selection)", do="link", link=end))
    # ---- masses
    pm = spec.get("part_mass") or {}
    link_of = {i: L for L in links for i in L["parts"] if not L.get("inertial")}   # (a link with a given inertial: its parts do not weigh)
    given = [L["name"] for L in links if L.get("inertial")]
    if given:
        out.append(_f("info", "mass", f"{len(given)} links take a given inertial", "mass, centre and inertia as given ("
                      + ", ".join(sorted({(L["inertial"].get("from") or "typed") for L in links if L.get("inertial")})) + "): their parts' masses are not used; "
                      "clear it in the link (Mass tab) to weigh the parts again", do="mass"))
    printed = [i for i in link_of if part_category(model.part(i) or {}) == "printed" and not pm.get(str(i))]
    bought = [i for i in link_of if part_category(model.part(i) or {}) == "bought" and not pm.get(str(i))]
    guessed = [i for i in link_of if part_category(model.part(i) or {}) == "bought" and (pm.get(str(i)) or {}).get("est")]
    if printed:
        mats = sorted({link_of[i].get("material") for i in printed})
        out.append(_f("warn", "mass", f"{len(printed)} printed parts weighed as solid {', '.join(mats)}",
                      "a print is walls and infill, not solid metal: give them a filament and a fill (Mass → Printed parts)", do="mass", ids=printed))
    if bought:
        kinds = sorted({(model.part(i) or {}).get("name", "?") for i in bought})
        out.append(_f("warn", "mass", f"{len(bought)} bought parts weighed from their solid ({len(kinds)} kinds)",
                      "a vendor's STEP models a motor or a bearing as a plain solid: give each kind its datasheet mass (Mass → Bought parts): "
                      + ", ".join(kinds[:6]) + ("…" if len(kinds) > 6 else ""), do="mass", ids=bought))
    if guessed:
        kinds = sorted({(model.part(i) or {}).get("name", "?") for i in guessed})
        out.append(_f("info", "mass", f"{len(guessed)} bought parts estimated ({len(kinds)} kinds)",
                      "from their kind and exact volume (a motor about 2.9 g/cm³, a bearing steel): a datasheet's mass is better (Mass → Bought): "
                      + ", ".join(kinds[:6]) + ("…" if len(kinds) > 6 else ""), do="mass", ids=guessed))
    if link_mass:
        for L in links:
            kg = (link_mass.get(L["name"]) or (0.0,))[0]
            vol = sum(float((model.part(i) or {}).get("vol_cm3") or 0) for i in L["parts"]) * 1e-6
            if vol > 0 and kg > 0:
                d = kg / vol
                if not DENSITY_RANGE[0] <= d <= DENSITY_RANGE[1]:
                    out.append(_f("warn", "mass", f"{L['name']}: {kg:.3f} kg is {d:.0f} kg/m³ over its parts' volume",
                                  f"outside {DENSITY_RANGE[0]:.0f}–{DENSITY_RANGE[1]:.0f} kg/m³: check its typed mass or its parts' masses", do="mass"))
        typed = [L["name"] for L in links if L.get("mass_kg")]
        if typed:
            out.append(_f("info", "mass", f"typed masses: {', '.join(typed)}", "these links' masses are typed: their parts' own masses only share it out", do="mass"))
    if spec.get("reference") and link_mass:
        try:
            out += compare_spec(spec, link_mass, need_ref(spec["reference"]))["findings"]
        except Exception as e:  # noqa: BLE001
            out.append(_f("warn", "reference", "the reference URDF could not be read", f"{spec['reference']}: {type(e).__name__}: {e}", do="reference"))
    return out


def review_urdf(urdf: Path, spec: dict | None = None) -> list:
    """A built URDF: its size for a simulator and the studio's view, massless or tiny links, inertia against the link's size."""
    import xml.etree.ElementTree as ET

    urdf = Path(urdf)
    root = ET.parse(urdf).getroot()
    out = []
    links = root.findall("link")
    if len(links) > URDF_LINKS_MAX:
        out.append(_f("warn", "urdf", f"{len(links)} URDF links", "a viewer moves one node a joint every frame: fold the parts into their robot links "
                      "(Simplify for simulation)", do="urdf"))
    faces = 0
    try:
        import trimesh

        for m in root.iter("mesh"):
            par = m
            vis = any(v.find("geometry/mesh") is m for v in root.iter("visual"))
            if not vis:
                continue
            p = urdf.parent / (par.get("filename") or "")
            if p.is_file():
                faces += len(trimesh.load(p, force="mesh").faces)
    except Exception:  # noqa: BLE001
        faces = -1
    if faces > VISUAL_FACES_MAX:
        out.append(_f("warn", "urdf", f"{faces / 1e3:.0f} k visual faces", f"over {VISUAL_FACES_MAX / 1e3:.0f} k: the studio's view and Isaac Sim slow down; "
                      "choose a lower visual detail (Simplify for simulation)", do="urdf"))
    for ln in links:
        ine = ln.find("inertial")
        if ine is None:
            continue
        m = float(ine.find("mass").get("value", 0))
        it = ine.find("inertia")
        if 0 < m < 1e-3 and (ln.find("visual") is not None or ln.find("collision") is not None):
            out.append(_f("warn", "urdf", f"{ln.get('name')}: {m * 1e3:.2f} g", "a link this light next to heavy ones makes a simulator stiff (small time "
                          "steps): fold it into its neighbour or check its parts", do="urdf"))
        if it is not None and m > 0:
            I = np.array([float(it.get(k, 0)) for k in ("ixx", "iyy", "izz")])
            boxes = []
            for v in ln.findall("visual"):
                mesh = v.find("geometry/mesh")
                p = urdf.parent / (mesh.get("filename") or "") if mesh is not None else None
                if p is not None and p.is_file():
                    try:
                        import trimesh

                        boxes.append(trimesh.load(p, force="mesh").extents)
                    except Exception:  # noqa: BLE001
                        pass
            if boxes:
                size = float(np.max(np.max(boxes, axis=0)))
                ref = m * size * size   # a rod of the link's size: its moment is about m L²/12; a point mass at L: m L²
                if I.max() > 2.0 * ref:
                    out.append(_f("warn", "urdf", f"{ln.get('name')}: inertia too big for its size",
                                  f"largest moment {I.max():.3g} kg·m² for {m:.3f} kg over {size * 1e3:.0f} mm (most a mass this size can have: {ref:.3g})", do="mass"))
    if spec is not None:
        tip = (spec.get("tip") or {}).get("link")
        if tip and tip not in {L["name"] for L in spec["links"]}:
            out.append(_f("fail", "frames", f"the end effector {tip} is not a link", "choose it again (Link → End effector)", do="link", link=spec["links"][-1]["name"]))
    return out


def compare(urdf: Path, ref: Path) -> dict:
    """Our URDF against a reference (the vendor's): the moving joints in order, each joint's place and the sense of its axis (with
    the reference turned about z to fit ours best: a robot built facing another way is still the same robot), and the mass each joint
    carries. -> {rows: [...], yaw_deg, total_kg: [ours, ref], findings}"""
    import pinocchio as pin

    def info(u):
        m = pin.buildModelFromUrdf(str(u))
        d = m.createData()
        q = pin.neutral(m)
        pin.forwardKinematics(m, d, q)
        pin.computeJointJacobians(m, d, q)
        rows = []
        for i in range(1, m.njoints):
            if m.joints[i].nv != 1:
                continue
            J = pin.getJointJacobian(m, d, i, pin.ReferenceFrame.WORLD)[:, m.joints[i].idx_v]
            w, v = J[3:], J[:3]
            if np.linalg.norm(w) > 1e-9:   # a revolute joint: its axis, and a point on it
                a = w / np.linalg.norm(w)
                p = d.oMi[i].translation
            else:   # prismatic: its direction, at the joint
                a = v / max(np.linalg.norm(v), 1e-12)
                p = d.oMi[i].translation
            sub = [k for k in range(i, m.njoints) if k == i or i in _ancestors(m, k)]
            rows.append({"name": m.names[i], "axis": a, "point": np.asarray(p, float), "carried_kg": float(sum(m.inertias[k].mass for k in sub)),
                         "own_kg": float(m.inertias[i].mass)})
        return rows, float(sum(I.mass for I in m.inertias))

    A, ma = info(urdf)
    B, mb = info(ref)
    findings = []
    n = min(len(A), len(B))
    if len(A) != len(B):
        findings.append(_f("warn", "joints", f"{len(A)} moving joints here, {len(B)} in the reference", "the joints are compared in order, up to the "
                           "shorter list (a gripper's fingers in one, not the other?)", do="urdf"))

    def turn(yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

    def line_dist(pa, a, pb, b):
        """How far apart two axes are (lines, not points: a point on an axis is anywhere along it)."""
        c = np.cross(a, b)
        w = pb - pa
        if np.linalg.norm(c) < 0.035:   # (within 2°: parallel; the skew formula is unstable there, its nearest points far away)
            return float(np.linalg.norm(w - (w @ a) * a))
        return abs(float(w @ c)) / float(np.linalg.norm(c))

    best = None
    for yaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        R = turn(yaw)
        off = A[0]["point"] - R @ B[0]["point"] if n else np.zeros(3)
        off[2] = 0.0   # (the reference's base may sit higher or lower: only the floor offset is fitted)
        # (how far apart the axes are, and how far from parallel: two crossing axes are 0 apart but not the same joint)
        err = sum(line_dist(A[k]["point"], A[k]["axis"], R @ B[k]["point"] + off, R @ B[k]["axis"])
                  + 0.05 * (1.0 - abs(float(A[k]["axis"] @ (R @ B[k]["axis"])))) for k in range(n))
        if best is None or err < best[0]:
            best = (err, yaw, R, off)
    _, yaw, R, off = best
    rows = []
    for k in range(n):
        a, b = A[k], B[k]
        bb = R @ b["axis"]
        dot = float(a["axis"] @ bb)
        sense = "same" if dot > 0.98 else "opposite" if dot < -0.98 else "different"
        dist = line_dist(a["point"], a["axis"], R @ b["point"] + off, bb) * 1e3
        rows.append({"joint": a["name"], "ref_joint": b["name"], "sense": sense, "angle_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, abs(dot))))), 2),
                     "axis_apart_mm": round(dist, 1), "carried_kg": [round(a["carried_kg"], 3), round(b["carried_kg"], 3)],
                     "own_kg": [round(a["own_kg"], 3), round(b["own_kg"], 3)]})
        if sense == "opposite":
            findings.append(_f("warn", "joints", f"{a['name']} turns the other way from the reference's {b['name']}",
                               "a positive angle moves it the other way: flip its axis (Joint → ⇄ Flip) to match the real motor's sense", do="joint", joint=a["name"]))
        elif sense == "different":
            findings.append(_f("fail", "joints", f"{a['name']}'s axis is {rows[-1]['angle_deg']:.0f}° off the reference's {b['name']}", "check its axis", do="joint", joint=a["name"]))
        if dist > 5.0:
            findings.append(_f("warn", "joints", f"{a['name']}'s axis is {dist:.0f} mm from the reference's", "check its bore (or the reference's joints are "
                               "in another order)", do="joint", joint=a["name"]))
    if abs(math.degrees(yaw)) > 1:
        findings.append(_f("warn", "frames", f"the robot is turned {math.degrees(yaw):+.0f}° about z from the reference",
                           "set the base's frame so the robot faces as the reference does (Link → Frame)", do="frame"))
    if mb > 0 and abs(ma / mb - 1) > 0.1:
        findings.append(_f("warn", "mass", f"{ma:.2f} kg here, {mb:.2f} kg in the reference ({100 * (ma / mb - 1):+.0f} %)",
                           "the whole robot, base included: check the parts' materials and masses (Mass: printed parts a fill, bought parts their datasheet mass)", do="mass"))
    return {"rows": rows, "yaw_deg": round(math.degrees(yaw), 1), "total_kg": [round(ma, 3), round(mb, 3)], "findings": findings}


def _ancestors(m, k) -> set:
    out, p = set(), m.parents[k]
    while p > 0:
        out.add(p)
        p = m.parents[p]
    return out


# ---------------------------------------------------------------- the definition against a reference URDF (no URDF built)
_REF_CACHE: dict = {}


def reference_joints(ref: Path) -> dict:
    """A reference URDF's moving joints in chain order, as built (q = 0): name, axis, point, limits, effort, velocity, the mass of the
    body it moves (its fixed children with it), and the base's mass. Kept while the file is unchanged."""
    import xml.etree.ElementTree as ET

    import pinocchio as pin

    ref = need_ref(ref)
    key = (str(ref), ref.stat().st_mtime)
    if key in _REF_CACHE:
        return _REF_CACHE[key]
    m = pin.buildModelFromUrdf(str(ref))
    d = m.createData()
    q = pin.neutral(m)
    pin.forwardKinematics(m, d, q)
    pin.computeJointJacobians(m, d, q)
    lim = {j.get("name"): j for j in ET.parse(ref).getroot().findall("joint")}
    rows = []
    for i in range(1, m.njoints):
        if m.joints[i].nv != 1:
            continue
        J = pin.getJointJacobian(m, d, i, pin.ReferenceFrame.WORLD)[:, m.joints[i].idx_v]
        w, v = J[3:], J[:3]
        prism = np.linalg.norm(w) < 1e-9
        a = (v if prism else w) / max(np.linalg.norm(v if prism else w), 1e-12)
        el = lim.get(m.names[i])
        L = el.find("limit") if el is not None else None
        g = (lambda k: float(L.get(k)) if L is not None and L.get(k) not in (None, "") else None)
        Mi = d.oMi[i]
        In = m.inertias[i]
        rows.append({"name": m.names[i], "type": "prismatic" if prism else "revolute", "axis": a, "point": np.asarray(Mi.translation, float),
                     "R": np.asarray(Mi.rotation, float), "lower": g("lower"), "upper": g("upper"), "effort": g("effort"), "velocity": g("velocity"),
                     "own_kg": float(In.mass), "parent": int(m.parents[i]), "jid": i,
                     # the body's inertia in the reference's world (as built): its centre, and about it
                     "com_w": np.asarray(Mi.act(In.lever), float), "I_w": Mi.rotation @ np.asarray(In.inertia, float) @ Mi.rotation.T})
    I0 = m.inertias[0]
    out = {"rows": rows, "base_kg": float(I0.mass), "base_com_w": np.asarray(I0.lever, float), "base_I_w": np.asarray(I0.inertia, float),
           "total_kg": float(sum(I.mass for I in m.inertias)), "path": str(ref)}
    _REF_CACHE.clear()
    _REF_CACHE[key] = out
    return out


def chain_joints(spec: dict) -> list:
    """The spec's moving joints from the base to the end of the longest chain (the order a reference lists them)."""
    from model_crafter.frames import chain_end

    par = {L["name"]: L.get("parent") for L in spec["links"]}
    by = {L["name"]: L for L in spec["links"]}
    path, n = [], chain_end(spec)
    while n and len(path) < 1000:
        path.append(n)
        n = par.get(n)
    out = []
    for n in reversed(path):
        L = by[n]
        if L.get("parent") and L.get("joint") and L["joint"].get("type") != "fixed":
            out.append(L)
    rest = [L for L in spec["links"] if L.get("parent") and L.get("joint") and L["joint"].get("type") != "fixed" and L not in out]
    return out + rest


def with_fixed(spec: dict, link_mass: dict) -> dict:
    """{link: (kg,)} with the links fixed to it counted in (a gripper's palm with the last link): the body its joint moves."""
    par = {L["name"]: L.get("parent") for L in spec["links"]}
    fixed = {L["name"] for L in spec["links"] if L.get("parent") and (L.get("joint") or {}).get("type") == "fixed"}
    out = {n: 0.0 for n in par}
    for n in par:
        t = n
        while t in fixed:
            t = par[t]
        out[t] = out.get(t, 0.0) + float((link_mass.get(n) or (0.0,))[0])
    return {n: (v,) for n, v in out.items()}


def compare_spec(spec: dict, link_mass: dict, ref: Path) -> dict:
    """The robot's definition against a reference URDF: each moving joint (in chain order) where its axis is and the sense it turns,
    with the reference turned about z to fit (and the base frame that would make it face as the reference does), the mass each
    link has, the limits and drives. -> {rows, yaw_deg, base_frame, total_kg, findings, agree}"""
    from model_crafter.frames import frame_matrix

    R = reference_joints(ref)
    link_mass = with_fixed(spec, link_mass)
    base = next((L for L in spec["links"] if not L.get("parent")), spec["links"][0])
    Rb = frame_matrix(base.get("frame"))
    o = np.asarray(spec.get("origin_mm") or [0, 0, 0], float) * 1e-3
    mine = chain_joints(spec)
    A = []
    for L in mine:
        J = L["joint"]
        A.append({"name": J["name"], "link": L["name"], "axis": Rb.T @ (np.asarray(J["axis"], float) / (np.linalg.norm(J["axis"]) or 1)),
                  "point": Rb.T @ (np.asarray(J["origin_mm"], float) * 1e-3 - o), "kg": float((link_mass.get(L["name"]) or (0.0,))[0]), "J": J})
    B = R["rows"]
    n = min(len(A), len(B))
    findings = []

    def turn(yaw):
        c, s_ = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])

    def line_dist(pa, a, pb, b):
        c = np.cross(a, b)
        w = pb - pa
        if np.linalg.norm(c) < 0.035:   # (within 2°: parallel; the skew formula is unstable there, its nearest points far away)
            return float(np.linalg.norm(w - (w @ a) * a))
        return abs(float(w @ c)) / float(np.linalg.norm(c))

    def fit_off(T):   # the shift that puts the reference's axes on ours (least squares, across each axis: a point on an axis is anywhere along it)
        if not n:
            return np.zeros(3)
        Ms, vs = np.zeros((3, 3)), np.zeros(3)
        for k in range(n):
            u = A[k]["axis"]
            P = np.eye(3) - np.outer(u, u)
            Ms += P
            vs += P @ (A[k]["point"] - T @ B[k]["point"])
        return np.linalg.lstsq(Ms, vs, rcond=None)[0]

    best = None
    for yaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        T = turn(yaw)
        off = fit_off(T)
        err = sum(line_dist(A[k]["point"], A[k]["axis"], T @ B[k]["point"] + off, T @ B[k]["axis"]) + 0.05 * (1 - abs(float(A[k]["axis"] @ (T @ B[k]["axis"]))))
                  for k in range(n))
        if best is None or err < best[0]:
            best = (err, yaw, T, off)
    _, yaw, T, off = best
    rows = []
    # the reference's mass a link of ours: its joint's body, the base its base; joints of the reference beyond ours (a gripper's
    # fingers) go with our last link
    ref_kg = [B[k]["own_kg"] for k in range(n)]
    if n and len(B) > n:
        ref_kg[-1] += sum(b["own_kg"] for b in B[n:])
    to_cad = lambda x: Rb @ (T @ x + off) + o   # noqa: E731  (a reference point -> ours, as built, CAD metres)
    Rc = Rb @ T   # a reference direction -> CAD

    def body(ks):   # the reference's bodies ks as one (their masses added about their joint centre), in our CAD frame
        ms = [(B[k]["own_kg"], to_cad(B[k]["com_w"]), Rc @ B[k]["I_w"] @ Rc.T) for k in ks if B[k]["own_kg"] > 0]
        M = sum(x[0] for x in ms)
        if M <= 0:
            return None
        c = sum(x[0] * x[1] for x in ms) / M
        I = sum(x[2] + x[0] * ((x[1] - c) @ (x[1] - c) * np.eye(3) - np.outer(x[1] - c, x[1] - c)) for x in ms)
        return {"mass": M, "com": c, "I": I}

    ref_bodies = [body([k] + (list(range(n, len(B))) if k == n - 1 else [])) for k in range(n)]
    b0 = {"mass": R["base_kg"], "com": to_cad(R["base_com_w"]), "I": Rc @ R["base_I_w"] @ Rc.T} if R["base_kg"] > 0 else None
    for k in range(n):
        a, b = A[k], B[k]
        bb = T @ b["axis"]
        dot = float(a["axis"] @ bb)
        sense = "same" if dot > 0.98 else "opposite" if dot < -0.98 else "different"
        dist = line_dist(a["point"], a["axis"], T @ b["point"] + off, bb) * 1e3
        J = a["J"]
        deg = 180 / math.pi if b["type"] == "revolute" else 1e3
        lim = None if b["lower"] is None else ([round(b["lower"] * deg, 6), round(b["upper"] * deg, 6)] if sense != "opposite" else
                                               [round(-b["upper"] * deg, 6), round(-b["lower"] * deg, 6)])
        length = [round(line_dist(A[k - 1]["point"], A[k - 1]["axis"], a["point"], a["axis"]) * 1e3, 1),
                  round(line_dist(B[k - 1]["point"], B[k - 1]["axis"], b["point"], b["axis"]) * 1e3, 1)] if k else None
        rows.append({"joint": a["name"], "link": a["link"], "ref_joint": b["name"], "sense": sense, "axis_apart_mm": round(dist, 1), "length_mm": length,
                     "kg": [round(a["kg"], 4), round(ref_kg[k], 4)], "limits": [[J.get("lower"), J.get("upper")], lim],
                     "effort": [J.get("effort"), b["effort"]], "velocity": [J.get("velocity"), b["velocity"]]})
    base_kg = [round(float((link_mass.get(base["name"]) or (0.0,))[0]), 4), round(R["base_kg"], 4)]
    tot = [round(sum(float(v[0]) for v in link_mass.values()), 3), round(R["total_kg"], 3)]
    # what disagrees
    if len(A) != len(B):
        findings.append(_f("info", "reference", f"{len(A)} moving joints here, {len(B)} in the reference",
                           "compared in order up to the shorter list; the reference's extra joints (a gripper's fingers?) count with the last link", do="reference"))
    for r in rows:
        if r["sense"] == "opposite":
            findings.append(_f("warn", "reference", f"{r['joint']} turns the other way from {r['ref_joint']}", "Make it agree → joint senses flips it", do="reference"))
        elif r["sense"] == "different":
            findings.append(_f("fail", "reference", f"{r['joint']}'s axis is not the reference's {r['ref_joint']}", "check its axis (Joint)", do="joint", joint=r["joint"]))
        if r["axis_apart_mm"] > 5:
            findings.append(_f("warn", "reference", f"{r['joint']}'s axis is {r['axis_apart_mm']:.0f} mm from {r['ref_joint']}'s", "check its bore", do="joint", joint=r["joint"]))
        if r["kg"][1] > 0 and abs(r["kg"][0] / r["kg"][1] - 1) > 0.15:
            findings.append(_f("warn", "reference", f"{r['link']}: {r['kg'][0]:.3f} kg, the reference {r['kg'][1]:.3f} kg",
                               "its parts' masses (Mass), or Make it agree → link masses", do="reference"))
        if r["limits"][1] and [round(float(x or 0), 1) for x in r["limits"][0]] != [round(x, 1) for x in r["limits"][1]]:
            findings.append(_f("info", "reference", f"{r['joint']}: limits {r['limits'][0][0]}…{r['limits'][0][1]}, the reference {r['limits'][1][0]}…{r['limits'][1][1]}",
                               "Make it agree → limits and drives", do="reference"))
    if base_kg[1] > 0 and abs(base_kg[0] / base_kg[1] - 1) > 0.15:
        findings.append(_f("warn", "reference", f"the base: {base_kg[0]:.3f} kg, the reference {base_kg[1]:.3f} kg", "Mass, or Make it agree → link masses", do="reference"))
    Rn = Rb @ T   # the base frame that turns the robot to face as the reference does
    bf = {"z": [round(float(x), 6) for x in Rn[:, 2]], "x": [round(float(x), 6) for x in Rn[:, 0]]}
    if abs(math.degrees(yaw)) > 1:
        findings.append(_f("warn", "reference", f"the robot is turned {math.degrees(yaw):+.0f}° from the reference", "Make it agree → facing turns the base's frame",
                           do="reference"))
    for r in rows:
        if r["length_mm"] and abs(r["length_mm"][0] - r["length_mm"][1]) > 2.0:
            findings.append(_f("warn", "reference", f"{r['joint']}: {r['length_mm'][0]} mm from the joint before, the reference {r['length_mm'][1]} mm",
                               "the link's length (between the two joints' axes): check the joint's bore, or Make it agree → joint frames", do="joint", joint=r["joint"]))
    agree = not any(f["level"] in ("fail", "warn") for f in findings)
    # what Make it agree → joint frames and inertias would set (CAD, as built): a joint's axis, point and frame, the base's origin; a link's inertial
    snap = []
    for k in range(n):
        b = B[k]
        Rj = Rc @ b["R"]
        snap.append({"link": A[k]["link"], "axis": [round(float(x), 9) for x in Rc @ b["axis"]], "origin_mm": [round(float(x) * 1e3, 4) for x in to_cad(b["point"])],
                     "frame": {"z": [round(float(x), 9) for x in Rj[:, 2]], "x": [round(float(x), 9) for x in Rj[:, 0]]},
                     "inertial": None if ref_bodies[k] is None else {"mass": round(ref_bodies[k]["mass"], 6), "com_mm": [round(float(x) * 1e3, 4) for x in ref_bodies[k]["com"]],
                                                                    "I": [[float(f"{v:.6g}") for v in r_] for r_ in ref_bodies[k]["I"]]}})
    base_snap = {"origin_mm": [round(float(x) * 1e3, 4) for x in to_cad(np.zeros(3))], "frame": bf,
                 "inertial": None if b0 is None else {"mass": round(b0["mass"], 6), "com_mm": [round(float(x) * 1e3, 4) for x in b0["com"]], "I": [[float(f"{v:.6g}") for v in r_] for r_ in b0["I"]]}}
    return {"rows": rows, "yaw_deg": round(math.degrees(yaw), 1), "base_frame": bf, "base_kg": base_kg, "total_kg": tot, "findings": findings,
            "agree": agree, "joints": [len(A), len(B)], "path": R["path"], "snap": snap, "base_snap": base_snap}


def make_agree(spec: dict, link_mass: dict, ref: Path, what: list) -> tuple[dict, list]:
    """The spec changed to agree with the reference: what ⊂ {senses, facing, limits, masses}. -> (new spec, what was done)."""
    import copy

    c = compare_spec(spec, link_mass, ref)
    sp = copy.deepcopy(spec)
    by = {L["name"]: L for L in sp["links"]}
    done = []
    lumped = {L["parent"] for L in sp["links"] if L.get("parent") and (L.get("joint") or {}).get("type") == "fixed"}
    if lumped and {"inertias", "masses"} & set(what):   # (the reference's body has them in one: given to the link, the fixed ones would count twice)
        what = [w for w in what if w not in ("inertias", "masses")]
        done.append(f"masses left as they are: {', '.join(sorted(lumped))} has links fixed to it (Take the reference's robot sets each)")
    if "facing" in what and abs(c["yaw_deg"]) > 1:
        base = next(L for L in sp["links"] if not L.get("parent"))
        base["frame"] = c["base_frame"]
        done.append(f"base frame turned {c['yaw_deg']:+.0f}°")
    for r in c["rows"]:
        L = by[r["link"]]
        J = L["joint"]
        if "senses" in what and r["sense"] == "opposite":
            J["axis"] = [-float(x) for x in J["axis"]]
            if J.get("type") in ("revolute", "prismatic"):
                J["lower"], J["upper"] = -float(J.get("upper", 180)), -float(J.get("lower", -180))
            done.append(f"{J['name']} flipped")
            r = {**r, "sense": "same", "limits": [r["limits"][0], None if r["limits"][1] is None else [-r["limits"][1][1], -r["limits"][1][0]]]}
        if "limits" in what:
            lim = r["limits"][1]
            if lim and "frames" in what and r["sense"] == "opposite":   # (the reference's own axis taken over: its limits as they are)
                lim = [-lim[1], -lim[0]]
            if lim:
                J["lower"], J["upper"] = lim
            if r["effort"][1]:
                J["effort"] = round(float(r["effort"][1]), 4)
            if r["velocity"][1]:
                J["velocity"] = round(float(r["velocity"][1]), 4)
            done.append(f"{J['name']} limits and drive")
        if "masses" in what and "inertias" not in what and r["kg"][1] > 0:
            L["mass_kg"] = round(float(r["kg"][1]), 5)
            done.append(f"{L['name']} {L['mass_kg']} kg")
    if "frames" in what:   # the reference's joint axes, points and frames, its base's origin: the URDF's joints where the reference has them
        base = next(L for L in sp["links"] if not L.get("parent"))
        sp["origin_mm"] = c["base_snap"]["origin_mm"]
        base["frame"] = c["base_snap"]["frame"]
        for x in c["snap"]:
            L = by[x["link"]]
            L["joint"]["axis"], L["joint"]["origin_mm"], L["frame"] = x["axis"], x["origin_mm"], x["frame"]
        done.append(f"{len(c['snap'])} joints' axes, points and frames, the base's origin")
    if "inertias" in what:   # the reference's link masses, centres and inertias, given (they replace the parts')
        base = next(L for L in sp["links"] if not L.get("parent"))
        if c["base_snap"]["inertial"]:
            base["inertial"] = {**c["base_snap"]["inertial"], "from": f"the reference {Path(c['path']).name}"}
            base["mass_kg"] = None
        for x in c["snap"]:
            if x["inertial"]:
                by[x["link"]]["inertial"] = {**x["inertial"], "from": f"the reference {Path(c['path']).name}"}
                by[x["link"]]["mass_kg"] = None
        done.append("the links' inertias")
    if "masses" in what and "inertias" not in what and c["base_kg"][1] > 0:
        base = next(L for L in sp["links"] if not L.get("parent"))
        base["mass_kg"] = round(float(c["base_kg"][1]), 5)
        done.append(f"{base['name']} {base['mass_kg']} kg")
    return sp, done


def agreement(urdf: Path, ref: Path) -> dict:
    """A built URDF against the reference, number by number: each moving joint (in order) where it is (its origin), its frame, the sense
    of its axis, the link's length, limits, effort and speed; each link's mass, centre of mass and inertia (the reference's extra
    joints, a gripper's fingers, with the last link); the base's. The reference is turned about z and shifted to fit (least squares
    across the axes). -> {rows, base, yaw_deg, total_kg, findings, agree}"""
    A, B = reference_joints(urdf), reference_joints(ref)
    a_rows, b_rows = A["rows"], B["rows"]
    n = min(len(a_rows), len(b_rows))

    def turn(yaw):
        c, s_ = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])

    def line_dist(pa, a, pb, b):
        c = np.cross(a, b)
        w = pb - pa
        if np.linalg.norm(c) < 0.035:
            return float(np.linalg.norm(w - (w @ a) * a))
        return abs(float(w @ c)) / float(np.linalg.norm(c))

    def fit(T):
        Ms, vs = np.zeros((3, 3)), np.zeros(3)
        for k in range(n):
            u = a_rows[k]["axis"]
            P = np.eye(3) - np.outer(u, u)
            Ms += P
            vs += P @ (a_rows[k]["point"] - T @ b_rows[k]["point"])
        off = np.linalg.lstsq(Ms, vs, rcond=None)[0] if n else np.zeros(3)
        err = sum(line_dist(a_rows[k]["point"], a_rows[k]["axis"], T @ b_rows[k]["point"] + off, T @ b_rows[k]["axis"])
                  + 0.05 * (1 - abs(float(a_rows[k]["axis"] @ (T @ b_rows[k]["axis"])))) for k in range(n))
        return err, off

    best = min(((fit(turn(y)), y) for y in (0.0, math.pi / 2, math.pi, -math.pi / 2)), key=lambda x: x[0][0])
    (_, off), yaw = best
    T = turn(yaw)

    def body(rows, ks, Tm=np.eye(3), o=np.zeros(3)):
        ms = [(rows[k]["own_kg"], Tm @ rows[k]["com_w"] + o, Tm @ rows[k]["I_w"] @ Tm.T) for k in ks if rows[k]["own_kg"] > 0]
        M = sum(x[0] for x in ms)
        if M <= 0:
            return None
        c = sum(x[0] * x[1] for x in ms) / M
        I = sum(x[2] + x[0] * ((x[1] - c) @ (x[1] - c) * np.eye(3) - np.outer(x[1] - c, x[1] - c)) for x in ms)
        return M, c, I

    rows, findings = [], []
    rel = lambda x, y: float(np.abs(x - y).max() / max(np.abs(y).max(), 1e-12))   # noqa: E731
    for k in range(n):
        a, b = a_rows[k], b_rows[k]
        ka = [k] + (list(range(n, len(a_rows))) if k == n - 1 else [])
        kb = [k] + (list(range(n, len(b_rows))) if k == n - 1 else [])
        ba, bb = body(a_rows, ka), body(b_rows, kb, T, off)
        Rb_ = T @ b["R"]
        dot = float(a["axis"] @ (T @ b["axis"]))
        frame_deg = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(a["R"].T @ Rb_) - 1) / 2))))
        r = {"joint": a["name"], "ref_joint": b["name"], "sense": "same" if dot > 0.98 else "opposite" if dot < -0.98 else "different",
             "origin_apart_mm": round(float(np.linalg.norm(a["point"] - (T @ b["point"] + off))) * 1e3, 2), "frame_deg": round(frame_deg, 2),
             "length_mm": [round(line_dist(a_rows[k - 1]["point"], a_rows[k - 1]["axis"], a["point"], a["axis"]) * 1e3, 2),
                           round(line_dist(b_rows[k - 1]["point"], b_rows[k - 1]["axis"], b["point"], b["axis"]) * 1e3, 2)] if k else None,
             "mass": [round(ba[0], 4) if ba else 0, round(bb[0], 4) if bb else 0],
             "com_apart_mm": round(float(np.linalg.norm(ba[1] - bb[1])) * 1e3, 2) if ba and bb else None,
             "inertia_diff_pct": round(100 * rel(ba[2], bb[2]), 2) if ba and bb else None,
             "limits": [[a["lower"], a["upper"]], [b["lower"], b["upper"]]], "effort": [a["effort"], b["effort"]], "velocity": [a["velocity"], b["velocity"]]}
        rows.append(r)
        bad = []
        if r["sense"] != "same":
            bad.append(f"turns {r['sense']}")
        if r["origin_apart_mm"] > 1:
            bad.append(f"origin {r['origin_apart_mm']} mm off")
        if r["frame_deg"] > 1:
            bad.append(f"frame {r['frame_deg']}° off")
        if r["length_mm"] and abs(r["length_mm"][0] - r["length_mm"][1]) > 1:
            bad.append(f"length {r['length_mm'][0]} / {r['length_mm'][1]} mm")
        if r["mass"][1] > 0 and abs(r["mass"][0] / r["mass"][1] - 1) > 0.02:
            bad.append(f"mass {r['mass'][0]} / {r['mass'][1]} kg")
        if r["com_apart_mm"] is not None and r["com_apart_mm"] > 2:
            bad.append(f"centre of mass {r['com_apart_mm']} mm off")
        if r["inertia_diff_pct"] is not None and r["inertia_diff_pct"] > 5:
            bad.append(f"inertia {r['inertia_diff_pct']} % off")
        lim = r["limits"]
        if lim[1][0] is not None and lim[0][0] is not None and (abs(lim[0][0] - lim[1][0]) > 1e-3 or abs(lim[0][1] - lim[1][1]) > 1e-3):
            bad.append("limits")
        if r["effort"][1] and r["effort"][0] != r["effort"][1]:
            bad.append(f"torque {r['effort'][0]} / {r['effort'][1]}")
        if bad:
            findings.append(_f("warn" if any(w.startswith(("turns", "origin", "frame", "length")) for w in bad) else "info", "reference",
                               f"{a['name']} differs from {b['name']}: {', '.join(bad)}", "Check Robot → Reference → Make it agree", do="reference"))
    b0a = (A["base_kg"], A["base_com_w"], A["base_I_w"])
    b0b = (B["base_kg"], T @ B["base_com_w"] + off, T @ B["base_I_w"] @ T.T)
    base = {"mass": [round(b0a[0], 4), round(b0b[0], 4)], "com_apart_mm": round(float(np.linalg.norm(b0a[1] - b0b[1])) * 1e3, 2),
            "inertia_diff_pct": round(100 * rel(b0a[2], b0b[2]), 2) if b0b[0] > 0 else None}
    if len(a_rows) != len(b_rows):
        findings.append(_f("info", "reference", f"{len(a_rows)} moving joints here, {len(b_rows)} in the reference", "the reference's extra joints counted with the last link", do="reference"))
    if abs(math.degrees(yaw)) > 1:
        findings.append(_f("warn", "reference", f"turned {math.degrees(yaw):+.0f}° from the reference", "Make it agree → facing", do="reference"))
    agree = not any(f["level"] in ("warn", "fail") for f in findings)
    return {"rows": rows, "base": base, "yaw_deg": round(math.degrees(yaw), 1), "total_kg": [round(A["total_kg"], 4), round(B["total_kg"], 4)],
            "findings": findings, "agree": agree}
