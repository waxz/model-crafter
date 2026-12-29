"""The whole robot taken from a reference URDF (the vendor's), its shapes from the STEP: the URDF then made is the reference's robot.

    ref_path("~/a.urdf" | "$STUDIO_EXAMPLES/x/a.urdf")     the reference's file (~ and variables allowed), or None when it is not there
    from_reference(model, urdf, log) -> (spec, report)      its links, joints (fixed and mimic ones too), frames, limits, inertias and
                                                            colours; each CAD part in the link whose mesh it lies on
    same_robot(urdf, ref) -> {...}                          two URDFs link by link and joint by joint, by name: the largest differences

How a part finds its link: the STEP and the reference (at q = 0) are the same robot, so their surfaces lie on each other once the STEP
is turned about z (0, 90, 180 or 270 degrees) and shifted. The shift is fitted on the surfaces (each sampled point to the plane of
the nearest reference point; the worst third left out), then every part goes to the link whose surface its own points are nearest to
on average (a bearing or screw between two links, nearly as near to both: to the one its sub-assembly is in), and takes the colour of the visual it lies on. The STEP must
be drawn in the reference's zero pose: when the surfaces do not lie on each other (over FIT_MM), it is refused, not guessed.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from model_crafter.frames import _floats, _inv, _pose
from model_crafter.model import shared_depth, sub_of

FIT_MM = 2.0          # the fitted surfaces' median distance at most: more and it is another robot, or another pose
FAR_M = 0.005         # a point further than this from a link's surface counts as this far
TIE_MM = 0.3          # two links this close to equally near: a tie
PER_LINK, PER_PART = 40_000, 300   # points sampled on a link's visuals, on a part


def ref_path(s) -> Path | None:
    if not s:
        return None
    p = Path(os.path.expandvars(str(s))).expanduser()
    return p if p.is_file() else None


def need_ref(s) -> Path:
    p = ref_path(s)
    if p is None:
        raise ValueError(f"no reference URDF at {s}" + (f" ({os.path.expandvars(str(s))})" if "$" in str(s) else ""))
    return p


# ---------------------------------------------------------------- a URDF read as it is written
def _inertial(link) -> dict | None:
    """{mass, com, I (about the com, the link's axes)} of a <link>, None without one."""
    e = link.find("inertial")
    if e is None or e.find("mass") is None:
        return None
    T = _pose(e)
    g = {k: float(e.find("inertia").get(k, 0)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
    I = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]], [g["ixz"], g["iyz"], g["izz"]]])
    return {"mass": float(e.find("mass").get("value", 0)), "com": T[:3, 3], "I": T[:3, :3] @ I @ T[:3, :3].T}


def read_urdf(path: Path) -> dict:
    """{name, links: {name: {el, inertial, T (at q = 0, in the root's frame)}}, joints: {name: {...}}, order: links, parents first}."""
    root = ET.fromstring(Path(path).read_bytes().lstrip(b"\xef\xbb\xbf"))
    els = {L.get("name"): L for L in root.findall("link")}
    joints, by_child = {}, {}
    for j in root.findall("joint"):
        lim, ax, mi = j.find("limit"), j.find("axis"), j.find("mimic")
        d = {"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"), "T": _pose(j),
             "axis": np.asarray(_floats(ax.get("xyz")) if ax is not None else [1.0, 0, 0], float),
             "limit": {k: float(lim.get(k)) for k in ("lower", "upper", "effort", "velocity") if lim.get(k) not in (None, "")} if lim is not None else {},
             "mimic": {"joint": mi.get("joint"), "multiplier": float(mi.get("multiplier", 1)), "offset": float(mi.get("offset", 0))} if mi is not None else None}
        joints[d["name"]] = by_child[d["child"]] = d
    order, T = [], {}
    todo = [n for n in els if n not in by_child]
    while todo:
        n = todo.pop(0)
        order.append(n)
        T[n] = T[by_child[n]["parent"]] @ by_child[n]["T"] if n in by_child else np.eye(4)
        todo += [d["child"] for d in joints.values() if d["parent"] == n]
    colors = {m.get("name"): m.find("color").get("rgba") for m in root.findall("material") if m.find("color") is not None}
    return {"name": root.get("name") or "robot", "path": Path(path), "order": order, "joints": joints, "by_child": by_child, "colors": colors,
            "links": {n: {"el": els[n], "inertial": _inertial(els[n]), "T": T[n]} for n in order}}


def _mesh_file(urdf: Path, name: str) -> Path | None:
    name = name.replace("file://", "")
    if name.startswith("package://"):
        rel = Path(*Path(name[len("package://"):]).parts[1:])
        return next((d / rel for d in urdf.parents if (d / rel).is_file()), None)
    p = Path(name) if Path(name).is_absolute() else urdf.parent / name
    return p if p.is_file() else None


def _shapes(R: dict, link: str) -> list[tuple]:
    """A link's visuals (its collisions when it has none), in the root's frame: [(mesh, #rrggbb or None)]."""
    import trimesh

    el, out = R["links"][link]["el"], []
    for tag in ("visual", "collision"):
        for v in el.findall(tag):
            m, g = None, v.find("geometry")
            me = g.find("mesh") if g is not None else None
            if me is not None:
                f = _mesh_file(R["path"], me.get("filename", ""))
                if f is not None:
                    m = trimesh.load(f, force="mesh")
                    m.apply_scale(_floats(me.get("scale")) if me.get("scale") else [1.0, 1.0, 1.0])
            elif g is not None and g.find("box") is not None:
                m = trimesh.creation.box(_floats(g.find("box").get("size")))
            elif g is not None and g.find("cylinder") is not None:
                m = trimesh.creation.cylinder(float(g.find("cylinder").get("radius")), float(g.find("cylinder").get("length")))
            elif g is not None and g.find("sphere") is not None:
                m = trimesh.creation.icosphere(radius=float(g.find("sphere").get("radius")))
            if m is None or not len(m.faces):
                continue
            m.apply_transform(R["links"][link]["T"] @ _pose(v))
            mat = v.find("material")
            rgba = None if mat is None else mat.find("color").get("rgba") if mat.find("color") is not None else R["colors"].get(mat.get("name"))
            hx = "#" + "".join(f"{round(255 * min(1.0, max(0.0, c))):02x}" for c in _floats(rgba, 4)[:3]) if rgba else None
            out.append((m, hx))
        if out:
            break
    return out


# ---------------------------------------------------------------- surfaces laid on each other
def _sample(v, f, n: int, rng) -> tuple[np.ndarray, np.ndarray]:
    """n points spread evenly over a mesh's area, and the normal at each."""
    tri = np.asarray(v, float)[np.asarray(f)]
    c = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    a = np.linalg.norm(c, axis=1)
    if not a.sum() > 0:
        return np.zeros((0, 3)), np.zeros((0, 3))
    k = np.searchsorted(np.cumsum(a), rng.random(n) * a.sum()).clip(0, len(a) - 1)
    r1, r2 = np.sqrt(rng.random((n, 1))), rng.random((n, 1))
    return tri[k, 0] * (1 - r1) + tri[k, 1] * (r1 * (1 - r2)) + tri[k, 2] * (r1 * r2), c[k] / np.maximum(a[k], 1e-30)[:, None]


class _Surface:
    """Sampled points with normals: how far other points are from it (to the plane at the nearest sample)."""

    def __init__(self, p, n, label):
        from scipy.spatial import cKDTree

        self.p, self.n, self.label, self.tree = p, n, label, cKDTree(p)

    def dist(self, x, far=FAR_M):
        d, i = self.tree.query(x, distance_upper_bound=far)
        hit = np.isfinite(d)
        out = np.full(len(x), far)
        k = i[hit]
        out[hit] = np.minimum(np.abs(np.einsum("ij,ij->i", x[hit] - self.p[k], self.n[k])), far)
        # (a sample's plane reaches past the surface's edge: beyond the samples' spacing, their distance counts too)
        out[hit] = np.maximum(out[hit], d[hit] - self.gap)
        return out, i, hit

    @property
    def gap(self):
        if not hasattr(self, "_gap"):
            d, _ = self.tree.query(self.p[:: max(1, len(self.p) // 2000)], k=2)
            self._gap = 3 * float(np.median(d[:, 1]))
        return self._gap


def lay(points: np.ndarray, S: _Surface) -> dict:
    """The turn about z and the shift that lay the STEP's points on the reference's surface: {R, off, yaw_deg, mm (the median
    distance)}; reference = R · CAD + off."""
    best = None
    lo, hi = S.p.min(0), S.p.max(0)
    for yaw in (0, 90, 180, 270):
        c, s = round(math.cos(math.radians(yaw))), round(math.sin(math.radians(yaw)))
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        x = points @ R.T
        off = (lo + hi) / 2 - (x.min(0) + x.max(0)) / 2
        if best is not None and np.abs((x.max(0) - x.min(0)) - (hi - lo)).max() > 0.1:   # (another shape of box: not this turn)
            continue
        for far in (0.03, 0.03, 0.01, 0.01, 0.005, 0.003, 0.003, 0.002, 0.002, 0.002):
            d, i = S.tree.query(x + off, distance_upper_bound=far)
            k = np.isfinite(d)
            if k.sum() < 50:
                break
            n, q = S.n[i[k]], S.p[i[k]]
            e = np.einsum("ij,ij->i", q - (x[k] + off), n)
            keep = np.abs(e) <= np.quantile(np.abs(e), 0.67)
            off = off + np.linalg.lstsq(n[keep], e[keep], rcond=1e-3)[0]
        mm = float(np.median(S.dist(x + off)[0])) * 1e3
        if best is None or mm < best["mm"]:
            best = {"R": R, "off": off, "yaw_deg": yaw, "mm": mm}
    return best


# ---------------------------------------------------------------- the robot taken over
def from_reference(model, urdf: Path, log=print) -> tuple[dict, dict]:
    """The spec of the reference's robot, with the STEP's parts as its shapes; -> (spec, {yaw_deg, fit_mm, links: [...], left_out})."""
    R = read_urdf(urdf)
    rng = np.random.default_rng(0)
    log(f"reading {Path(urdf).name}: {len(R['links'])} links")
    surf, left = {}, []
    for n in R["order"]:
        sh = _shapes(R, n)
        if not sh:
            left.append(n)
            continue
        area = np.array([m.area for m, _ in sh])
        cnt = np.maximum(300, (PER_LINK * area / area.sum()).astype(int))
        ps = [_sample(m.vertices, m.faces, int(c), rng) for (m, _), c in zip(sh, cnt)]
        surf[n] = _Surface(np.vstack([p for p, _ in ps]), np.vstack([q for _, q in ps]), np.repeat(np.arange(len(sh)), [len(p) for p, _ in ps]))
        surf[n].hex = [h for _, h in sh]
    for n in left:
        if any(d["parent"] == n for d in R["joints"].values()) or R["by_child"].get(n, {}).get("type") != "fixed":
            raise ValueError(f"the reference's link {n} has no mesh here: its parts cannot be told")
    if not surf:
        raise ValueError("the reference URDF has no meshes beside it: its links' parts cannot be told")
    z = model.meshes()
    pts = {p["id"]: _sample(z[f"v{p['id']}"], z[f"f{p['id']}"], PER_PART, rng)[0] for p in model.parts if f"v{p['id']}" in z.files}
    pts = {k: v for k, v in pts.items() if len(v)}
    log("laying the STEP on the reference")
    allp = _Surface(np.vstack([s.p for s in surf.values()]), np.vstack([s.n for s in surf.values()]), None)
    big = np.vstack([v[::3] for v in pts.values()])
    T = lay(big[rng.permutation(len(big))[:20_000]], allp)
    if T["mm"] > FIT_MM:
        raise ValueError(f"the STEP does not lie on the reference's meshes ({T['mm']:.1f} mm apart at best): another robot, or drawn in another pose "
                         "than the URDF's zero")
    to_cad = lambda x: (np.asarray(x, float) - T["off"]) @ T["R"]   # noqa: E731  (a row vector times R: Rᵀ x)
    rot = T["R"].T
    scores, first = {}, {}
    for pid, x in pts.items():
        y = x @ T["R"].T + T["off"]
        sc = {n: s.dist(y) for n, s in surf.items() if np.all(y.max(0) > s.p.min(0) - FAR_M) and np.all(y.min(0) < s.p.max(0) + FAR_M)}
        mm = {n: float(v[0].mean()) * 1e3 for n, v in sc.items()}
        if mm and min(mm.values()) < 900 * FAR_M:   # (else on no link: the reference does not have this part)
            scores[pid] = (sc, mm)
            first[pid] = min(mm, key=mm.get)
    # a small part between two links (a bearing, a screw) lies on both about as well: the link most of its sub-assembly is in, of those
    depth, group = shared_depth(model.parts), {}
    for p in model.parts:
        group[p["id"]] = sub_of(p.get("group", ""), depth)
    votes: dict = {}
    for pid, n in first.items():
        g = votes.setdefault(group[pid], {})
        g[n] = g.get(n, 0) + 1
    parts, colors, how = {n: [] for n in surf}, {}, {n: [] for n in surf}
    for pid, (sc, mm) in scores.items():
        n = first[pid]
        near = [k for k, v in mm.items() if v <= 1.25 * mm[n] + TIE_MM]
        if len(near) > 1 and group[pid] != "(top)":
            n = max(near, key=lambda k: (votes[group[pid]].get(k, 0), -mm[k]))
        d, i, hit = sc[n]
        parts[n].append(pid)
        how[n].append(mm[n])
        if hit.any():
            hx = surf[n].hex[np.bincount(surf[n].label[i[hit]]).argmax()]
            if hx:
                colors[str(pid)] = hx
    empty = [n for n in surf if not parts[n]]
    if empty:
        raise ValueError(f"no part of the STEP lies on the reference's {', '.join(empty)}")
    num = lambda v, k: [round(float(a), k) for a in v]   # noqa: E731
    src = f"the reference {Path(urdf).name}"
    links = []
    motor = {(L.get("joint") or {}).get("name"): (L.get("joint") or {}).get("motor") for L in model.spec.get("links") or []}   # (kept, by the joint's name)
    mats = {L["name"]: L.get("material") for L in model.spec.get("links") or []}
    for n in R["order"]:
        if n in left:
            continue
        L, W, j = R["links"][n], R["links"][n]["T"], R["by_child"].get(n)
        F = rot @ W[:3, :3]
        ine = L["inertial"]
        C = F @ ine["I"] @ F.T if ine else None
        J = None
        if j:
            deg = 1e3 if j["type"] == "prismatic" else 180 / math.pi   # (the spec: degrees, or millimetres)
            ax = F @ (j["axis"] / (np.linalg.norm(j["axis"]) or 1)) if j["type"] != "fixed" else F[:, 2]
            J = {"name": j["name"], "type": j["type"], "axis": num(ax, 12), "origin_mm": num(to_cad(W[:3, 3]) * 1e3, 7),
                 "lower": round(j["limit"].get("lower", -math.pi) * deg, 10), "upper": round(j["limit"].get("upper", math.pi) * deg, 10),
                 "effort": j["limit"].get("effort", 10.0), "velocity": j["limit"].get("velocity", 3.0)}
            if motor.get(j["name"]):
                J["motor"] = motor[j["name"]]
            if j["mimic"]:
                J["mimic"] = dict(j["mimic"])
        links.append({"name": n, "parts": sorted(parts[n]), "material": mats.get(n) or "aluminium 6061-T6", "mass_kg": None, "parent": j["parent"] if j else None, "joint": J,
                      "color": None, "frame": {"z": num(F[:, 2], 12), "x": num(F[:, 0], 12)},
                      "inertial": {"mass": ine["mass"], "com_mm": num(to_cad((W @ np.append(ine["com"], 1))[:3]) * 1e3, 7),
                                   "I": [[float(f"{v:.12g}") for v in r] for r in C], "from": src} if ine and ine["mass"] > 0 else None})
    # the tip: down the chain from the base until it forks (a gripper's palm, where its fingers start) or ends
    kids = {n: [d["child"] for d in R["joints"].values() if d["parent"] == n and d["child"] not in left] for n in R["order"]}
    tip = R["order"][0]
    while len(kids[tip]) == 1:
        tip = kids[tip][0]
    # what the parts weigh: as set before; a motor the library knows, its datasheet's mass
    from model_crafter import motors

    mass = {c["id"]: c.get("mass") for c in motors.catalog()}
    pm = {str(p["id"]): {"kg": float(mass[k])} for p in model.parts for k in [motors.match(p["name"])] if k and mass.get(k)}
    pm.update(model.spec.get("part_mass") or {})
    placed = {i for v in parts.values() for i in v}
    spec = {"name": R["name"], "origin_mm": num(to_cad(np.zeros(3)) * 1e3, 7), "links": links, "colors": colors, "part_mass": pm, "collide": model.spec.get("collide") or {},
            "tip": {"link": tip, "point_mm": None, "frame": None}, "build": dict(model.spec.get("build") or {}), "asset": dict(model.spec.get("asset") or {}), "reference": model.spec.get("reference")}
    rep = {"yaw_deg": T["yaw_deg"], "fit_mm": round(T["mm"], 3), "tip": tip, "no_mesh": left, "left_out": [p["name"] for p in model.parts if p["id"] not in placed],
           "links": [{"link": n, "parts": len(parts[n]), "apart_mm": round(float(np.mean(how[n])), 2)} for n in parts]}
    log(f"{len(links)} links, {sum(len(v) for v in parts.values())} of {len(model.parts)} parts, {T['mm']:.2f} mm apart (median)")
    return spec, rep


# ---------------------------------------------------------------- two URDFs, name by name
SAME = {"origin_mm": 0.001, "turn_deg": 0.001, "axis_deg": 0.001, "limits": 1e-6, "drive": 1e-6, "mass_kg": 1e-6, "com_mm": 0.001, "inertia_pct": 0.01}


def same_robot(urdf: Path, ref: Path) -> dict:
    """Is it the same robot, written the same way: the same links and joints by name, parents, types and mimics, and the largest
    difference of each number (SAME: the most allowed). The meshes are not compared here. -> {same, links, joints, worst, diffs}"""
    A, B = read_urdf(urdf), read_urdf(ref)
    diffs, worst = [], {k: 0.0 for k in SAME}

    def put(k, v, where):
        worst[k] = max(worst[k], float(v))
        if v > SAME[k]:
            diffs.append(f"{where}: {k} {v:.4g} apart")

    turn = lambda M: math.degrees(math.asin(min(1.0, np.linalg.norm(M - np.eye(3)) / math.sqrt(8)))) * 2   # noqa: E731
    for what in ("links", "joints"):
        for n in B[what]:
            if n not in A[what]:
                diffs.append(f"no {what[:-1]} {n}")
        for n in A[what]:
            if n not in B[what]:
                diffs.append(f"{what[:-1]} {n} is not in the reference")
    for n in set(A["links"]) & set(B["links"]):
        a, b = A["links"][n]["inertial"], B["links"][n]["inertial"]
        if (a is None) != (b is None):
            diffs.append(f"{n}: an inertial in one only")
        elif a:
            put("mass_kg", abs(a["mass"] - b["mass"]), n)
            put("com_mm", np.linalg.norm(a["com"] - b["com"]) * 1e3, n)
            put("inertia_pct", 100 * np.abs(a["I"] - b["I"]).max() / max(np.abs(b["I"]).max(), 1e-12), n)
    for n in set(A["joints"]) & set(B["joints"]):
        a, b = A["joints"][n], B["joints"][n]
        for k in ("type", "parent", "child", "mimic"):
            if a[k] != b[k]:
                diffs.append(f"{n}: {k} {a[k]}, the reference {b[k]}")
        D = _inv(b["T"]) @ a["T"]
        put("origin_mm", np.linalg.norm(a["T"][:3, 3] - b["T"][:3, 3]) * 1e3, n)
        put("turn_deg", turn(D[:3, :3]), n)
        if b["type"] != "fixed":
            u, v = (x["axis"] / (np.linalg.norm(x["axis"]) or 1) for x in (a, b))
            put("axis_deg", math.degrees(2 * math.asin(min(1.0, np.linalg.norm(u - v) / 2))), n)
            for k in ("lower", "upper"):
                put("limits", abs(a["limit"].get(k, 0) - b["limit"].get(k, 0)), n)
            for k in ("effort", "velocity"):
                put("drive", abs(a["limit"].get(k, 0) - b["limit"].get(k, 0)), n)
    return {"same": not diffs, "links": [len(A["links"]), len(B["links"])], "joints": [len(A["joints"]), len(B["joints"])],
            "worst": {k: float(f"{v:.2g}") for k, v in worst.items()}, "diffs": diffs}
