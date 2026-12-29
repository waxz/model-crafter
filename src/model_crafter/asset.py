"""A STEP as an asset of robotnode's world (robotnode/assets): a table, a cabinet, a bin, a fixture; no links or joints needed. With
`joints`, a machine: the links and joints of the robot definition (robot.json), as a belt, a pusher, a lift, a turntable have them.

    <to>/<name>/<name>.urdf       one link (joints: one a link of the definition): the shape to see (STL meshes, one a colour), the shapes that collide
    <to>/<name>/asset.yaml        its kind, category, size, and what is yours to add, kept by the next export: its sensors' beams; a
                                  machine's surfaces (which links carry, how fast), actuators (what a motor's positions are called), accel
    <to>/<name>/meshes/*.stl

What collides is made to be exact and few, a part at a time (fit_part): a box or a cylinder when the part is one; a part of flat square
faces (a bin, a frame, a bracket) cut along them into boxes; a slim profile as the bar round it; the rest in convex pieces. A simulator
closes every mesh with its convex hull, so a bin left as one mesh would be a solid block. Which parts collide can be chosen (the robot
definition's "collide", model.COLLIDE): only what a parcel may touch, say; the others are seen and passed through. A slim part drawn where
a sensor looks is its beam: not a shape, but a line in the asset.yaml's sensors that the simulator sees along. The result is then looked at from above
(look_down): where the colliding shape is higher or lower than the shape seen, the export says so.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

CATEGORIES = ("equipment", "device", "safety", "conveyor", "sensor")
KINDS = ("equipment", "work_table")   # (work_table: robot-studio stands a robot on it)
COLLISIONS = ("fit", "convex", "none")
UP = {"z": np.eye(3), "y": np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]]), "x": np.array([[0.0, 0, -1], [0, 1, 0], [1, 0, 0]])}   # the CAD's axis that is up -> z
LIBRARY = "robotnode/src/robotnode/assets/library"
GOOD = 0.97      # a box or cylinder is the part when the part fills this much of it
SMALL = 0.03     # parts under this share of the asset's size do not collide
SLIM = 0.1       # m: a long part no thicker than this may be closed to a bar
MAX_CUTS = 24    # cutting planes an axis
MAX_BOXES = 64   # boxes a part
WHOLE = (0.15, 0.1)   # a part under this share of the asset's size, and under this (m), is not split: its hull is off by less than itself


# ---------------------------------------------------------------- which parts collide
def colliding(model) -> dict:
    """{part id: what it collides as: its own choice, or the rule's (fit, convex or none)}, by the parts' boxes: what the page shows."""
    from model_crafter.model import collide_of

    rest, own = collide_of(model.spec)
    bb = np.array([p["bbox_mm"] for p in model.parts if own.get(p["id"]) not in ("beam", "curtain")] or [[0] * 6], float)
    least = SMALL * float(np.linalg.norm(bb[:, 3:].max(0) - bb[:, :3].min(0)))
    size = lambda p: float(np.linalg.norm(np.subtract(p["bbox_mm"][3:], p["bbox_mm"][:3])))  # noqa: E731
    return {p["id"]: own.get(p["id"]) or ("none" if p.get("kind") == "small" and len(model.parts) > 1 or size(p) < least else rest) for p in model.parts}


def ray(v: np.ndarray) -> list[np.ndarray]:
    """A slim part's middle line, end to end: from the top when it stands, else from its lower x or y."""
    c = v.mean(0)
    a = np.linalg.svd(v - c, full_matrices=False)[2]
    e = np.ptp((v - c) @ a.T, axis=0)
    k = int(np.argmax(e))
    if e[k] < 5 * max(np.delete(e, k)):
        raise ValueError("not a beam: a slim bar or cylinder, five times as long as it is thick, from where the sensor looks to where it ends")
    h = (v - c) @ a.T
    mid = c + ((h.max(0) + h.min(0)) / 2) @ a
    d = a[k] * e[k] / 2
    m = int(np.argmax(np.abs(d)))
    if (d[m] < 0) != (m == 2):
        d = -d
    return [mid - d, mid + d]


def _sensors(rays: list[tuple], kept: list[dict], warnings: list) -> list[dict]:
    """The asset.yaml's sensors: the ones written by hand, then the parts' (rays: [(name, beam or curtain, its line)]): a photo-eye a beam,
    the curtain's together one laser banner. A name, kind or mount given to a part's sensor in the yaml stays."""
    hand, was = [s for s in kept if "part" not in s], {s["part"]: s for s in kept if "part" in s}
    out = [(n, "ir_sensor", [r]) for n, how, r in rays if how == "beam"]
    if c := [r for _, how, r in rays if how == "curtain"]:
        mid = np.array([(a + b) / 2 for a, b in c])
        out.append(("curtain", "laser_banner", [c[i] for i in np.argsort(mid[:, int(np.argmax(np.ptp(mid, axis=0)))], kind="stable")]))
        if len(c) not in (16, 24, 32):
            warnings.append(f"the light curtain has {len(c)} beams: 16, 24 or 32 are whole bytes on robotnode's fieldbus")
    beams_of = lambda s: np.array(s.get("beams") or [], float)  # noqa: E731
    for n, kind, beams in out:   # (written by hand before it was drawn: the same beams are one sensor, not two)
        same = next((s for s in hand if s.get("kind") == kind and beams_of(s).shape == np.shape(beams) and np.allclose(beams_of(s), beams, atol=5e-3)), None)
        if same is not None:
            hand.remove(same)
            was[n] = {**same, **was.get(n, {})}
    rows = []
    for n, kind, beams in out:
        s = {"part": n, "kind": kind}
        if len(out) + len(hand) > 1:   # (one alone goes by the asset's name)
            s["name"] = re.sub(r"[^A-Za-z0-9_]", "_", n)[:40]
        if kind == "laser_banner" and all(abs(b[2] - a[2]) > 0.9 * np.linalg.norm(b - a) for a, b in beams):
            s["mount"] = "top"
        s.update({k: was[n][k] for k in ("name", "kind", "mount") if k in was.get(n, {})})
        rows.append({**s, "beams": [[[round(float(x), 5) + 0.0 for x in p] for p in b] for b in beams]})
    return hand + rows


# ---------------------------------------------------------------- one part: what collides
def _box(lo, hi, R=None) -> dict:
    """A box from its corners in the frame R (its axes the columns)."""
    R = np.eye(3) if R is None else R
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return {"type": "box", "size": (hi - lo).tolist(), "pos": R @ ((lo + hi) / 2), "R": R}


def _upright(R: np.ndarray) -> np.ndarray:
    """The same box axes, named and signed so that they are turned as little as possible from x, y, z."""
    left, out = [0, 1, 2], np.zeros((3, 3))
    for k in (2, 0, 1):   # (z first: a box's height is its z)
        j = max(left, key=lambda c: abs(R[k, c]))
        left.remove(j)
        out[:, k] = R[:, j] * (1 if R[k, j] >= 0 else -1)
    if np.linalg.det(out) < 0:
        out[:, 1] *= -1
    return out


def _frames(mesh) -> list[np.ndarray]:
    """The frames a part's box may be in: the asset's own, then its tightest box's."""
    import trimesh

    out = [np.eye(3)]
    try:
        T, _ = trimesh.bounds.oriented_bounds(mesh)
        R = _upright(T[:3, :3].T)
        if not np.allclose(R, np.eye(3), atol=1e-4):
            out.append(R)
    except Exception:  # noqa: BLE001  (a flat mesh: no hull)
        pass
    return out


def _cylinder(mesh, vol: float) -> tuple[float, dict | None]:
    """The cylinder round a part about its own main axes: (the share of it the part fills, the cylinder)."""
    hull = mesh.convex_hull
    c, V = hull.center_mass, np.asarray(hull.vertices)
    best = (0.0, None)
    for a in np.linalg.eigh(hull.moment_inertia)[1].T:
        d = V - c
        h = d @ a
        r = float(np.linalg.norm(d - h[:, None] * a, axis=1).max())
        L = float(np.ptp(h))
        fill = vol / max(np.pi * r * r * L, 1e-18)
        if fill > best[0]:
            z = a if a[np.argmax(np.abs(a))] > 0 else -a
            x = np.cross([0.0, 1.0, 0.0] if abs(z[1]) < 0.9 else [1.0, 0.0, 0.0], z)
            x /= np.linalg.norm(x)
            best = (fill, {"type": "cylinder", "size": [r, L], "pos": c + a * (h.max() + h.min()) / 2, "R": np.stack([x, np.cross(z, x), z], 1)})
    return best


def _inside(V, F, xs, ys, zs) -> np.ndarray:
    """Whether the points of the grid xs, ys, zs are in a closed mesh: the faces crossed above each, counted."""
    T = V[F]
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    ok = np.abs(area) > 1e-14
    a, b, c, area = a[ok], b[ok], c[ok], area[ok]
    out = np.zeros((len(xs), len(ys), len(zs)), bool)
    for i, x in enumerate(xs):
        near = (np.minimum(np.minimum(a[:, 0], b[:, 0]), c[:, 0]) <= x) & (np.maximum(np.maximum(a[:, 0], b[:, 0]), c[:, 0]) >= x)
        A, B, C, W = a[near], b[near], c[near], area[near]
        for j, y in enumerate(ys):
            u = ((x - A[:, 0]) * (C[:, 1] - A[:, 1]) - (y - A[:, 1]) * (C[:, 0] - A[:, 0])) / W
            v = ((B[:, 0] - A[:, 0]) * (y - A[:, 1]) - (B[:, 1] - A[:, 1]) * (x - A[:, 0])) / W
            hit = (u >= 0) & (v >= 0) & (u + v <= 1)
            z = A[hit, 2] + u[hit] * (B[hit, 2] - A[hit, 2]) + v[hit] * (C[hit, 2] - A[hit, 2])
            out[i, j] = (z[None, :] > zs[:, None]).sum(1) % 2 == 1
    return out


def _merge(full: np.ndarray) -> list[tuple]:
    """The filled cells of a grid as few blocks: each grown from a cell as far as it goes, in the best of the six orders of the axes."""
    best = None
    for order in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
        g, out = full.copy(), []
        while g.any() and (best is None or len(out) < len(best)):
            lo = list(np.unravel_index(int(np.argmax(g)), g.shape))
            hi = [k + 1 for k in lo]
            for ax in order:
                while hi[ax] < g.shape[ax]:
                    s = [slice(p, q) for p, q in zip(lo, hi)]
                    s[ax] = slice(hi[ax], hi[ax] + 1)
                    if not g[tuple(s)].all():
                        break
                    hi[ax] += 1
            g[tuple(slice(p, q) for p, q in zip(lo, hi))] = False
            out.append((lo, hi))
        if not g.any() and (best is None or len(out) < len(best)):
            best = out
    return best or []


def cut_boxes(mesh, vol: float, R: np.ndarray) -> list[dict] | None:
    """A part cut along its own flat faces square to R's axes into boxes; None when that is not the part (round, slanted, too many)."""
    if not mesh.is_watertight:
        return None
    V, F = np.asarray(mesh.vertices) @ R, np.asarray(mesh.faces)
    N, A = np.asarray(mesh.face_normals) @ R, np.asarray(mesh.area_faces)
    cuts = []
    for k in range(3):
        flat = np.abs(N[:, k]) > 0.9999
        at, ar = V[F[flat, 0], k], A[flat]
        planes: list[list[float]] = []   # [where, area]
        for x, w in sorted(zip(at.tolist(), ar.tolist())):
            if planes and x - planes[-1][0] < 2e-4:
                planes[-1][1] += w
            else:
                planes.append([x, w])
        planes = sorted(sorted(planes, key=lambda p: -p[1])[:MAX_CUTS])
        c = [float(V[:, k].min()), *(p[0] for p in planes), float(V[:, k].max())]
        cuts.append(np.array([x for i, x in enumerate(c) if i == 0 or x - c[i - 1] > 2e-4]))
    if any(len(c) < 2 for c in cuts):
        return None
    d = [np.diff(c) for c in cuts]
    # two points a cell and axis: a cell half full is seen (each axis its own places: none on a triangle's edge, a square's diagonal is one)
    pts = [np.stack([c[:-1] + p * w, c[:-1] + q * w], 1).ravel() for c, w, (p, q) in zip(cuts, d, ((0.2513, 0.7391), (0.2237, 0.7719), (0.2371, 0.7643)))]
    if len(pts[0]) * len(pts[1]) * len(F) > 4e8:
        return None
    n = [len(w) for w in d]
    share = _inside(V, F, *pts).reshape(n[0], 2, n[1], 2, n[2], 2).mean((1, 3, 5))
    cell = d[0][:, None, None] * d[1][None, :, None] * d[2][None, None, :]
    full = share > 0.5
    if (np.minimum(share, 1 - share) * cell).sum() > (1 - GOOD) * vol or abs((cell * full).sum() - vol) > (1 - GOOD) * vol:
        return None
    blocks = _merge(full)
    if not blocks or len(blocks) > MAX_BOXES:
        return None
    return [_box([cuts[k][lo[k]] for k in range(3)], [cuts[k][hi[k]] for k in range(3)], R) for lo, hi in blocks]


def _pieces(w, vol: float, whole: float) -> tuple[list, list[str]]:
    """A part in convex pieces: its hull when that is nearly the part, or the part is under `whole` (m); else V-HACD's, the fewest that are
    the part to 10 %. Pieces that leave some of the part out (a mesh with gaps) are not taken: nothing may go through it."""
    import trimesh

    from model_crafter.urdf_builder import VHACD, covered_volume

    hull = w.convex_hull
    if float(np.linalg.norm(np.ptp(np.asarray(w.vertices), axis=0))) <= whole or float(hull.volume) <= 1.1 * vol:
        return [hull], []
    best = None
    for n in (8, 16, 32):
        try:
            got = trimesh.decomposition.convex_decomposition(w, **{**VHACD, "maxConvexHulls": n, "resolution": 150_000})
        except Exception as e:  # noqa: BLE001  (no vhacdx, or a mesh it cannot read)
            return [hull], [f"not split into pieces ({type(e).__name__}: {e}): one convex hull"]
        got = [trimesh.Trimesh(**p) if isinstance(p, dict) else p for p in (got if isinstance(got, list) else [got])]
        hulls = [h for h in (m.convex_hull for m in got if len(m.faces) >= 4) if abs(float(h.volume)) > 1e-12]
        c = covered_volume(hulls) / vol if hulls else 0.0
        if c >= 0.95 and (best is None or c < best[0]):
            best = (c, hulls)
        if best and best[0] <= 1.1:
            break
    return (best[1], []) if best else ([hull], ["its pieces would leave gaps: one convex hull, its hollows closed"])


def fit_part(mesh, vol: float | None = None, mode: str = "fit", whole: float = 0.0) -> tuple[str, list[dict], list[str]]:
    """What collides for a part (m; vol: its exact volume; whole: under this size its hull will do): (how, the shapes, notes).
    how: box, cylinder, boxes, bar, hull, pieces. mode: fit, convex, or the one shape asked for: box, cylinder (round it), hull."""
    from model_crafter.urdf_builder import weld

    w = weld(mesh)
    if mode == "hull":
        return "hull", [{"type": "mesh", "mesh": w.convex_hull}], []
    if mode == "cylinder":
        return "cylinder", [_cylinder(w, float(w.convex_hull.volume))[1]], []
    if mode == "box":   # (the asset's own axes unless a turned box is clearly smaller)
        V, Rs = np.asarray(w.vertices), _frames(w)
        size = [float(np.prod(np.ptp(V @ R, axis=0))) for R in Rs]
        R = Rs[-1] if size[-1] < 0.95 * size[0] else Rs[0]
        return "box", [_box((V @ R).min(0), (V @ R).max(0), R)], []
    vol = float(vol or abs(w.volume))
    frames = _frames(w)
    if mode == "fit" and vol > 0:
        V = np.asarray(w.vertices)
        boxes = [(vol / max(float(np.prod(np.ptp(V @ R, axis=0))), 1e-18), R) for R in frames]
        fill, R = boxes[0] if boxes[0][0] >= GOOD else max(boxes, key=lambda b: b[0])
        cfill, cyl = _cylinder(w, vol)
        if fill >= GOOD and fill >= cfill:
            return "box", [_box((V @ R).min(0), (V @ R).max(0), R)], []
        if cfill >= GOOD:
            return "cylinder", [cyl], []
        for R in frames:
            if (b := cut_boxes(w, vol, R)) is not None:
                return "boxes", b, []
        hull = float(w.convex_hull.volume)
        for R in frames[::-1]:   # (a tube, an aluminium profile: long and slim, its hollow of no use to what touches it)
            e = np.sort(np.ptp(V @ R, axis=0))
            if e[2] >= 3 * e[1] and e[1] <= SLIM:
                f, c = _cylinder(w, hull)
                if f >= GOOD:
                    return "bar", [c], []
                if hull / max(float(np.prod(e)), 1e-18) >= 0.9:
                    return "bar", [_box((V @ R).min(0), (V @ R).max(0), R)], []
    pieces, notes = _pieces(w, max(vol, 1e-18), whole)
    out = []
    for p in pieces:
        P = np.asarray(p.vertices)
        if mode == "fit" and abs(float(p.volume)) >= GOOD * float(np.prod(np.ptp(P, axis=0))):
            out.append(_box(P.min(0), P.max(0)))
        else:
            out.append({"type": "mesh", "mesh": p})
    return "hull" if len(out) == 1 else "pieces", out, notes


# ---------------------------------------------------------------- where it goes
def libraries() -> list[Path]:
    """The asset libraries of the studios on this machine (export.studio_workspaces)."""
    from model_crafter.export import studio_workspaces

    return [d for ws in studio_workspaces() if (d := ws.parent / LIBRARY).is_dir()]


def place(model, name: str, to: str | None = None) -> dict:
    """Where an asset would be written and whether it may: {path, exists, ok, why, library}. to: a library or another folder (its
    full path); by default the model's own folder's assets/."""
    from model_crafter.export import ROBOT_MARK

    n = re.sub(r"[^\w-]", "_", (name or "").strip()).strip("_")[:50]
    base = Path(os.path.expandvars((to or "").strip())).expanduser() if (to or "").strip() else model.out / "assets"
    if not n:
        return {"ok": False, "why": "a name for the asset"}
    if not base.is_absolute() or not base.parent.is_dir() or (base.exists() and not base.is_dir()):
        return {"ok": False, "why": f"no such folder: {base} (a full path, or one from ~)"}
    d = base / n
    lib = base.resolve() in [x.resolve() for x in libraries()]
    out = {"ok": True, "path": str(d), "name": n, "exists": d.exists(), "library": lib}
    made = set()
    if (base / "index.yaml").is_file():   # (the names a generator makes, one without a folder too)
        import yaml

        try:
            made = {e.get("name") for e in (yaml.safe_load((base / "index.yaml").read_text(encoding="utf-8")) or {}).get("assets") or []}
        except (yaml.YAMLError, AttributeError):
            pass
    if n in made or (d.exists() and not (d / ROBOT_MARK).is_file()):
        return {**out, "ok": False, "why": f"{n} is there already and was not written by model-crafter: choose another name"}
    return out


# ---------------------------------------------------------------- the check: seen from above
def look_down(urdf: Path, n: int = 48, seen: list | None = None) -> dict | None:
    """The height of what is seen and of what collides, straight down on a grid: {points, off_mm (95 % of the points within),
    closed_pct: higher by over 20 mm (a hollow closed), open_pct: lower by over 20 mm (a part that does not collide)}. seen: compare with
    these meshes [(vertices, faces)] in the asset's frame, not with all that is drawn (when only some parts were chosen to collide)."""
    try:
        import mujoco
    except ImportError:
        return None
    root, high, box = ET.parse(urdf).getroot(), {}, None
    up, off = {j.find("child").get("link"): j for j in root.findall("joint")}, {}

    def where(n):   # a link's origin (the export turns no link's frame)
        if n not in off:
            off[n] = where(up[n].find("parent").get("link")) + np.array([float(v) for v in up[n].find("origin").get("xyz").split()]) if n in up else np.zeros(3)
        return off[n]

    for tag in ("visual", "collision"):
        s = mujoco.MjSpec()
        for k, (v, f) in enumerate(seen if seen is not None and tag == "visual" else []):
            m = s.add_mesh(name=f"p{k}", uservert=np.asarray(v, float).ravel().tolist(), userface=np.asarray(f).ravel().tolist())
            m.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
            s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=m.name, contype=0, conaffinity=0)
            b = np.array([v.min(0), v.max(0)])
            box = b if box is None else np.array([np.minimum(box[0], b[0]), np.maximum(box[1], b[1])])
        for k, (el, t) in enumerate((el, where(ln.get("name"))) for ln in root.findall("link") for el in ln.findall(tag) if tag == "collision" or seen is None):
            g, o = el.find("geometry")[0], el.find("origin")
            kw = {"pos": t if o is None else t + [float(v) for v in o.get("xyz").split()], "quat": [1, 0, 0, 0] if o is None else _quat(_rot([float(v) for v in o.get("rpy").split()]))}
            if g.tag == "mesh":
                import trimesh

                q = trimesh.load(urdf.parent / g.get("filename"), force="mesh")
                m = s.add_mesh(name=f"m{k}", uservert=np.asarray(q.vertices).ravel().tolist(), userface=np.asarray(q.faces).ravel().tolist())
                m.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
                s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=m.name, contype=0, conaffinity=0, **kw)
                if tag == "visual":
                    b = q.bounds + t
                    box = b if box is None else np.array([np.minimum(box[0], b[0]), np.maximum(box[1], b[1])])
            elif g.tag == "box":
                s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[float(v) / 2 for v in g.get("size").split()], **kw)
            else:
                s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[float(g.get("radius")), float(g.get("length")) / 2, 0], **kw)
        if not list(root.iter(tag)) or box is None:
            return None
        M = s.compile()
        d = mujoco.MjData(M)
        mujoco.mj_forward(M, d)
        top, hit = box[1][2] + 0.1, np.zeros(1, np.int32)
        xy = [box[0][k] + (np.arange(n) + 0.4937) / n * (box[1][k] - box[0][k]) for k in (0, 1)]
        h = np.array([[mujoco.mj_ray(M, d, np.array([x, y, top]), np.array([0.0, 0, -1]), None, 1, -1, hit) for y in xy[1]] for x in xy[0]])
        high[tag] = np.where(h < 0, box[0][2], top - h)   # (nothing there: the asset's lowest point)
    a, b = high["visual"], high["collision"]
    there = (a > box[0][2] + 1e-6) | (b > box[0][2] + 1e-6)
    e = (b - a)[there] * 1e3
    return {"points": int(there.sum()), "off_mm": round(float(np.percentile(np.abs(e), 95)), 1), "closed_pct": round(100 * float((e > 20).mean()), 1),
            "open_pct": round(100 * float((e < -20).mean()), 1)}


def _rot(rpy) -> np.ndarray:
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def _rpy(R) -> list[float]:
    p = -np.arcsin(np.clip(R[2, 0], -1, 1))
    if abs(R[2, 0]) > 1 - 1e-9:   # (straight up or down: roll and yaw turn about one axis, all of it in the roll)
        return [float(np.arctan2(-R[1, 2], R[1, 1])) if p < 0 else float(np.arctan2(R[0, 1], R[1, 1])), float(p), 0.0]
    return [float(np.arctan2(R[2, 1], R[2, 2])), float(p), float(np.arctan2(R[1, 0], R[0, 0]))]


def _quat(R) -> list[float]:
    import trimesh

    T = np.eye(4)
    T[:3, :3] = R
    return trimesh.transformations.quaternion_from_matrix(T).tolist()


# ---------------------------------------------------------------- the export
def _joints(robot, model, order: list[dict], at: dict, R: np.ndarray, shift: np.ndarray, z) -> None:
    """The links' masses and the joints of a machine (urdf_builder.build's, in the asset's frame: every link's axes the asset's)."""
    from model_crafter import urdf_builder as ub
    from model_crafter.model import part_mass_model

    f3 = lambda v: " ".join(f"{x:.9g}" for x in np.asarray(v) + 0.0)  # noqa: E731
    exact, weigh = model.exact_mass(log=lambda s: None), part_mass_model(model.spec)
    for L in order:
        n, ids, o, link = at[ub._name(L["name"])]
        dens, kgs = weigh(L, ids)
        mass, com, I, *_ = ub.inertial([(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in ids], dens, L.get("mass_kg") or None, [exact.get(i) for i in ids], kgs)
        if L.get("inertial"):
            mass, com, I = float(L["inertial"]["mass"]), np.asarray(L["inertial"]["com_mm"], float) * 1e-3, np.asarray(L["inertial"]["I"], float)
        I = R @ I @ R.T
        el = ET.SubElement(link, "inertial")
        ET.SubElement(el, "origin", xyz=f3(R @ com + shift - o), rpy="0 0 0")
        ET.SubElement(el, "mass", value=f"{mass:.9g}")
        ET.SubElement(el, "inertia", **{f"i{'xyz'[a]}{'xyz'[b]}": f"{I[a, b]:.9g}" for a in range(3) for b in range(a, 3)})
        if not L.get("parent"):
            continue
        j, typ = L["joint"], L["joint"].get("type", "revolute")
        el = ET.SubElement(robot, "joint", name=ub._name(j.get("name") or f"{n}_joint"), type=typ)
        ET.SubElement(el, "parent", link=ub._name(L["parent"]))
        ET.SubElement(el, "child", link=n)
        ET.SubElement(el, "origin", xyz=f3(o - at[ub._name(L["parent"])][2]), rpy="0 0 0")
        if typ != "fixed":
            if j.get("mimic"):
                raise ValueError(f"joint {j['name']} follows another: an asset's joints have a motor each")
            ET.SubElement(el, "axis", xyz=f3(R @ ub._unit(j["axis"])))
            lim = {"effort": f"{float(j.get('effort', 100)):.9g}", "velocity": f"{float(j.get('velocity', 3.0)):.9g}"}
            if typ != "continuous":
                k = 1e-3 if typ == "prismatic" else np.pi / 180
                lo, hi = float(j.get("lower", -180)) * k, float(j.get("upper", 180)) * k
                if lo >= hi:
                    raise ValueError(f"joint {j['name']}: the lower limit must be below the upper")
                lim = {"lower": f"{lo:.9g}", "upper": f"{hi:.9g}", **lim}
            ET.SubElement(el, "limit", **lim)


def export_asset(model, name: str, to: str | None = None, *, parts: list[int] | None = None, category: str = "equipment", kind: str = "equipment",
                 description: str = "", up: str = "z", turn_deg: float = 0.0, origin: str = "floor", collision: str | None = None,
                 detail: str = "normal", joints: bool = False, machine: dict | None = None, log=print) -> dict:
    """The open STEP (or `parts` of it) as an asset. up: the CAD's axis that is up; turn_deg: then turned about z; origin: floor (the
    middle of its outline, its lowest point at 0) or cad (the file's own origin). joints: a machine, with the links and joints of the
    model's robot definition; the parts in none of its links are left out. collision: what the parts without a choice of their own
    (the definition's "collide") collide as: fit, convex, none; None: as the definition says. machine: {surfaces, actuators, accel} of a
    new asset.yaml; what is written in one there already stays."""
    import trimesh
    import yaml

    from model_crafter import frames, urdf_builder as ub
    from model_crafter.export import _swap_in
    from model_crafter.model import RAYS, collide_of, part_colors

    rest, own = collide_of(model.spec)
    collision = collision or rest
    for what, v, of in (("category", category, CATEGORIES), ("kind", kind, KINDS), ("up", up, tuple(UP)), ("origin", origin, ("floor", "cad")),
                        ("collision", collision, COLLISIONS), ("detail", detail, tuple(frames.DETAIL))):
        if v not in of:
            raise ValueError(f"{what}: {', '.join(of)}")
    at = place(model, name, to)
    if not at["ok"]:
        raise ValueError(at["why"])
    t0, name, dst = time.time(), at["name"], Path(at["path"])
    # what was written by hand into the yaml before stays
    kept = {}
    if (dst / "asset.yaml").is_file():
        try:
            kept = yaml.safe_load((dst / "asset.yaml").read_text(encoding="utf-8")) or {}
        except yaml.YAMLError as e:
            raise ValueError(f"{dst / 'asset.yaml'} cannot be read: mend it first, its sensors would be lost ({str(e).splitlines()[0]})") from None
    if not joints and (had := [k for k in ("surfaces", "actuators") if kept.get(k)]):
        raise ValueError(f"{name} is a machine (its asset.yaml has {' and '.join(had)}): export it with its joints (model-crafter asset --joints), or under another name")
    if joints:
        kept = {**(machine or {}), **{k: v for k, v in kept.items() if v}}
    order = ub.check(model.spec) if joints else []
    if joints:
        if parts is not None:
            raise ValueError("joints: the parts are the links'")
        parts = [i for L in order for i in L["parts"]]
    z = model.meshes()
    want = None if parts is None else {int(i) for i in parts}
    chosen = [p for p in model.parts if (want is None or p["id"] in want) and f"v{p['id']}" in z.files]
    rays = [p for p in chosen if own.get(p["id"]) in RAYS]   # (a sensor's beams: no shapes)
    chosen, want = [p for p in chosen if own.get(p["id"]) not in RAYS], None if want is None else want - {p["id"] for p in rays}
    if joints and (bare := [L["name"] for L in order if not want & set(L["parts"])]):
        raise ValueError(f"link {bare[0]}: only a sensor's beams in it")
    if not chosen or (joints and len(chosen) < len(want)):
        raise ValueError("no parts to make it of" if not chosen else "a link's part has no mesh: load all parts first")
    a = np.radians(float(turn_deg))
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]]) @ UP[up]
    R[np.abs(R) < 1e-12] = 0.0
    pts = {p["id"]: z[f"v{p['id']}"].astype(float) @ R.T for p in chosen}
    lo, hi = np.min([v.min(0) for v in pts.values()], 0), np.max([v.max(0) for v in pts.values()], 0)
    shift = -np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]) if origin == "floor" else np.zeros(3)
    pts = {i: v + shift for i, v in pts.items()}
    lo, hi = lo + shift, hi + shift
    diag = float(np.linalg.norm(hi - lo))

    work = model.out / "build" / "asset"
    shutil.rmtree(work, ignore_errors=True)
    (work / "meshes").mkdir(parents=True)
    robot = ET.Element("robot", name=name)
    # the links: [(name, its parts, its origin in the asset's frame, its element)]
    tree = [("base_link", [p["id"] for p in chosen], np.zeros(3))]
    if joints:
        tree = [(ub._name(L["name"]), [int(i) for i in L["parts"] if int(i) in want], R @ (np.asarray(L["joint"]["origin_mm"], float) * 1e-3) + shift if L.get("parent") else np.zeros(3))
                for L in order]
    tree = [(*t, ET.SubElement(robot, "link", name=t[0])) for t in tree]
    of = {i: t for t in tree for i in t[1]}
    if joints:
        _joints(robot, model, order, {t[0]: t for t in tree}, R, shift, z)

    # what is seen: a mesh a colour, cut down to the detail
    log(f"{len(chosen)} parts: the shape to see")
    ids = [p["id"] for p in chosen]
    links = [{"parts": [i for i in L["parts"] if i in pts], "color": L.get("color")} for L in model.spec.get("links") or []]
    inlink = {i for L in links for i in L["parts"]}
    colors = part_colors(model, {"links": [*links, {"parts": [i for i in ids if i not in inlink]}], "colors": model.spec.get("colors")})
    groups = [(t, *g) for t in tree for g in ub.colour_meshes(t[1], z, colors)]
    budget, total, faces = frames.DETAIL[detail], sum(len(g[3]) for g in groups), 0
    for k, ((_, _, o, link), hx, v, f) in enumerate(groups):
        m = ub.weld(trimesh.Trimesh(v @ R.T + shift - o, f, process=False))
        if budget:
            m = frames._decimate(m, max(100, int(budget * len(f) / max(total, 1))))
        fn = f"meshes/seen_{k}.stl"
        m.export(work / fn)
        faces += len(m.faces)
        el = ET.SubElement(link, "visual", name=f"seen_{k}")
        ET.SubElement(ET.SubElement(el, "geometry"), "mesh", filename=fn)
        ET.SubElement(ET.SubElement(el, "material", name=f"c_{hx[1:]}"), "color", rgba=ub._rgba(hx))

    # what collides, a part at a time; a part placed again (turned the same) takes the first one's shapes
    rows, warnings, seen, n_shapes, left, out, hit, called = [], [], {}, 0, 0, 0, [], {}
    for p in chosen:
        v, f, mode = pts[p["id"]], z[f"f{p['id']}"], own.get(p["id"], collision)
        if mode == "none":
            out += 1
            continue
        if p["id"] in own:
            pass
        elif p.get("kind") == "small" and len(chosen) > 1 or float(np.linalg.norm(np.ptp(v, axis=0))) < SMALL * diag:
            left += 1
            continue
        vol = (p.get("exact") or {}).get("vol_mm3")
        hit.append((v, f))
        key, c = (p["name"], mode, len(f), round(float(vol or 0), 1), tuple(np.round(np.ptp(v, axis=0), 5))), v.mean(0)
        old = next((o for o in seen.get(key, []) if len(o[1]) == len(v) and np.abs((o[1] - o[2]) - (v - c)).max() < 1e-5), None)
        if old is not None:
            how, shapes, d = old[0][0], old[0][1], c - old[2]
        else:
            log(f"{p['name']}: what collides")
            how, shapes, notes = fit_part(trimesh.Trimesh(v, f, process=False), vol * 1e-9 if vol else None, mode, min(WHOLE[0] * diag, WHOLE[1]))
            seen.setdefault(key, []).append(((how, shapes), v, c))
            d = np.zeros(3)
            warnings += [f"{p['name']}: {x}" for x in notes]
        _, _, o, link = of[p["id"]]
        d = d - o
        for s in shapes:
            n = re.sub(r"[^A-Za-z0-9_-]", "_", p["name"])[:40]   # (numbered a part: a surface that names it finds it when other parts change)
            called[n] = called.get(n, -1) + 1
            el = ET.SubElement(link, "collision", name=f"{n}_{called[n]}")
            if s["type"] == "mesh":
                fn = f"meshes/hull_{n_shapes}.stl"
                trimesh.Trimesh(np.asarray(s["mesh"].vertices) + d, s["mesh"].faces, process=False).export(work / fn)
                ET.SubElement(ET.SubElement(el, "geometry"), "mesh", filename=fn)
            else:
                ET.SubElement(el, "origin", xyz=" ".join(f"{x:.6g}" for x in np.asarray(s["pos"]) + d + 0.0), rpy=" ".join(f"{x:.6g}" for x in np.asarray(_rpy(s["R"])) + 0.0))
                g = ET.SubElement(el, "geometry")
                if s["type"] == "box":
                    ET.SubElement(g, "box", size=" ".join(f"{x:.6g}" for x in s["size"]))
                else:
                    ET.SubElement(g, "cylinder", radius=f"{s['size'][0]:.6g}", length=f"{s['size'][1]:.6g}")
            n_shapes += 1
        rows.append({"part": p["name"], "how": how, "shapes": len(shapes)})
    ET.indent(robot)
    urdf = work / f"{name}.urdf"
    urdf.write_text('<?xml version="1.0"?>\n' + ET.tostring(robot, encoding="unicode") + "\n", encoding="utf-8")

    log("the check from above")
    seen_from_above = look_down(urdf, seen=hit if out else None) if n_shapes else None   # (each link where it was drawn)
    if seen_from_above and seen_from_above["closed_pct"] > 2:
        warnings.append(f"at {seen_from_above['closed_pct']} % of the points from above, something collides over 20 mm above what is seen: a hollow may be closed")
    if seen_from_above and seen_from_above["open_pct"] > 2:
        warnings.append(f"at {seen_from_above['open_pct']} % of the points from above, what is seen does not collide (over 20 mm lower)")
    if n_shapes > 200:
        warnings.append(f"{n_shapes} colliding shapes: many of these in a world make its simulation slow")
    if not n_shapes and left:
        warnings.append("nothing collides: every part is too small")

    meta = {"name": name, "kind": kind, "category": category, "description": description.strip() or kept.get("description") or f"from {model.step.name}",
            "urdf": f"{name}.urdf", "source": {"step": model.step.name, "parts": len(chosen), "up": up, "turn_deg": float(turn_deg), "origin": origin, "collision": collision},
            "parts": len(groups) + n_shapes, "extent": {"min": [round(float(v), 4) + 0.0 for v in lo], "max": [round(float(v), 4) + 0.0 for v in hi]},
            "sensors": _rays(rays, [z[f"v{p['id']}"].astype(float) @ R.T + shift for p in rays], own, kept.get("sensors") or [], warnings)}
    if joints:
        rides = {ub._name(L["name"]) for L in order if L.get("parent") and _moves(order, L)}
        for L in order:
            if ub._name(L["name"]) in rides and (on := [p["name"] for p in rays if p["id"] in L["parts"]]):
                warnings.append(f"{', '.join(on)}: on {L['name']}, which moves: robotnode's beams stand still in the asset")
        for s in kept.get("surfaces") or []:
            if isinstance(s, dict) and (gone := {str(x) for x in s.get("parts") or []} - {c.get("name") for c in robot.iterfind(f"link[@name='{s.get('link')}']/collision")}):
                warnings.append(f"surface on {s.get('link')}: no collision {', '.join(sorted(gone))} there now: mend its parts in the asset.yaml")
        bare = {t[0] for t in tree if t[3].find("collision") is None}
        warnings += [f"surface on {s.get('link')}: nothing of that link collides, so it carries nothing and robotnode refuses it: choose its parts to collide"
                     for s in kept.get("surfaces") or [] if isinstance(s, dict) and s.get("link") in bare]
        meta.update({k: kept[k] for k in ("accel", "surfaces") if kept.get(k)})
        moving = [j.get("name") for j in robot.iter("joint") if j.get("type") != "fixed"]
        acts = [a for a in kept.get("actuators") or [] if isinstance(a, dict)]
        named = [j for a in acts for j in a.get("joints") or [a.get("joint")]]
        if gone := [j for j in named if j not in moving]:
            warnings.append(f"its actuators name {', '.join(map(str, gone))}: no such joint now, mend its asset.yaml")
        acts += [{"name": j, "joint": j} for j in moving if j not in named]   # (each joint has a motor: robotnode refuses one without)
        if acts:
            meta["actuators"] = acts
    was = kept.get("source") or {}
    if (hand := [s for s in meta["sensors"] if "part" not in s]) and any(was.get(k) != meta["source"][k] for k in ("up", "turn_deg", "origin")):
        warnings.append(f"its {len(hand)} sensor(s) are where they were, and the asset is turned or placed anew: check their beams")
    (work / "asset.yaml").write_text(f"# {name}: written by model-crafter. sensors: yours to add, [{{kind: ir_sensor, beams: [[[x, y, z], [x, y, z]]]}}] (m)\n"
                                     + ("# and what its links and joints do: surfaces: [{link, velocity: [x, y, z]}] (m/s), actuators: [{name, joint, positions: {home: 0, ...}}] (m, degrees)\n" if joints else "")
                                     + yaml.safe_dump(meta, default_flow_style=None, sort_keys=False, width=110, allow_unicode=True), encoding="utf-8")
    dst.parent.mkdir(exist_ok=True)
    _swap_in(work, dst, mark=True)
    hows = {}
    for r in rows:
        hows[r["how"]] = hows.get(r["how"], 0) + 1
    return {"path": str(dst), "name": name, "library": at["library"], "replaced": at["exists"], "size_m": [round(float(v), 3) for v in hi - lo], "parts": len(chosen),
            "seen": {"meshes": len(groups), "faces": faces, "faces_cad": total}, "shapes": n_shapes, "how": hows, "rows": rows, "small_left_out": left, "left_out": out, "beams": len(rays),
            "links": len(tree), "joints": sum(j.get("type") != "fixed" for j in robot.iter("joint")), "above": seen_from_above, "sensors": len(meta["sensors"]), "warnings": warnings, "seconds": round(time.time() - t0, 1),
            "use": json.dumps({"name": f"{name}_1", "asset": name if at["library"] else str(dst / f"{name}.urdf"), "pos": [0, 0, 0]})}


def _rays(rays, lines, own, kept, warnings) -> list[dict]:
    got = []
    for p, v in zip(rays, lines):
        try:
            got.append((p["name"], own[p["id"]], ray(v)))
        except ValueError as e:
            raise ValueError(f"{p['name']}: {e}") from None
    names = [g[0] for g in got if g[1] == "beam"]
    if twice := sorted({n for n in names if names.count(n) > 1}):   # (the same part placed twice: numbered)
        seen = {}
        for k, (n, how, r) in enumerate(got):
            if how == "beam" and n in twice:
                seen[n] = seen.get(n, 0) + 1
                got[k] = (f"{n}_{seen[n]}", how, r)
    return _sensors(got, [s for s in kept if isinstance(s, dict)], warnings)


def _moves(order: list[dict], L: dict) -> bool:
    by = {x["name"]: x for x in order}
    while L.get("parent"):
        if (L.get("joint") or {}).get("type", "revolute") != "fixed":
            return True
        L = by[L["parent"]]
    return False


def choose(model, asked: list[tuple[str, str]], rest: str | None = None) -> None:
    """Parts chosen by name ([(pattern, what they collide as)], * and ? allowed, the later over the earlier) into the robot definition."""
    from fnmatch import fnmatchcase

    from model_crafter.model import COLLIDE, clean_collide

    c = model.spec.get("collide") or {}
    parts = dict(c.get("parts") or {})
    for pat, how in asked:
        if how not in COLLIDE:
            raise ValueError(f"collide: {pat}={how}: {', '.join(COLLIDE)}")
        ids = [p["id"] for p in model.parts if fnmatchcase(p["name"].lower(), pat.lower())]
        if not ids:
            raise ValueError(f"no part is called {pat} (they are: {', '.join(sorted({p['name'] for p in model.parts})[:20])})")
        parts.update({str(i): how for i in ids})
    model.spec["collide"] = clean_collide({"rest": rest or c.get("rest"), "parts": parts}, {p["id"] for p in model.parts})


def options(model, given: dict) -> tuple[dict, str, str | None]:
    """(export_asset's options, the name, where to): what is given, else what the robot's file keeps (its "asset"); what is given is
    kept there too."""
    from model_crafter.model import clean_asset

    a = clean_asset({**(model.spec.get("asset") or {}), **{k: v for k, v in given.items() if v is not None}}, {p["id"] for p in model.parts})
    model.spec["asset"] = a
    opts = {k: v for k, v in a.items() if k not in ("name", "to")}
    if opts.get("joints"):   # (the links' parts)
        opts.pop("parts", None)
    return opts, a.get("name") or model.step.stem, a.get("to")


def main(argv) -> int:
    """model-crafter asset STEP --out DIR [--name NAME] [--to LIBRARY]: the STEP as an asset, without the page. An option not given is
    what the robot's file (DIR/robot.json "asset": the page's Export Asset) says; one given is kept there."""
    import argparse

    from model_crafter.frames import DETAIL
    from model_crafter.model import Model

    ap = argparse.ArgumentParser(prog="model-crafter asset", description=main.__doc__)
    ap.add_argument("step")
    ap.add_argument("--name", help="the asset's name (at first: the file's)")
    ap.add_argument("--out", required=True, help="model-crafter's own folder for this STEP (its cache is made once)")
    ap.add_argument("--to", help="the folder of assets it goes into: robotnode's library, a project's own (at first: DIR/assets, also \"\")")
    ap.add_argument("--category", choices=CATEGORIES, help="at first: equipment")
    ap.add_argument("--kind", choices=KINDS, help="at first: equipment; work_table: robot-studio stands a robot on it")
    ap.add_argument("--description")
    ap.add_argument("--up", choices=tuple(UP), help="the CAD's axis that is up (at first: z)")
    ap.add_argument("--turn", type=float, help="then turned about z, degrees")
    ap.add_argument("--origin", choices=("floor", "cad"), help="floor (at first): under its middle; cad: the file's own")
    ap.add_argument("--collision", choices=COLLISIONS, help="what the parts without a choice of their own collide as (none: only the chosen ones collide; default: "
                                                            "as DIR/robot.json says, else fit)")
    ap.add_argument("--collide", action="append", default=[], metavar="PART[=HOW]", help="these parts collide, by name (* and ? allowed); HOW: fit (default), box, "
                                                                                        "cylinder, hull, convex, none, or a sensor's ray: beam, curtain")
    ap.add_argument("--no-collide", action="append", default=[], metavar="PART", help="these parts are only seen. The choices are kept in DIR/robot.json")
    ap.add_argument("--joints", action=argparse.BooleanOptionalAction, help="a machine: with the links and joints of the robot definition (DIR/robot.json)")
    ap.add_argument("--spec", help="that definition from this robot.json")
    ap.add_argument("--detail", choices=tuple(DETAIL), help="the faces of the shape to see (at first: normal)")
    ap.add_argument("--all-parts", action="store_true", help="every part, when the page chose only some")
    a = ap.parse_args(argv)
    m = Model(Path(a.step).expanduser(), Path(a.out).expanduser().resolve())
    m.out.mkdir(parents=True, exist_ok=True)
    if a.spec and Path(a.spec).expanduser().resolve() != m.spec_file.resolve():
        import shutil as sh

        sh.copy2(Path(a.spec).expanduser(), m.spec_file)
    m.load(log=print)
    try:
        if a.collide or a.no_collide or a.collision:
            choose(m, [((c.rpartition("=")[0], c.rpartition("=")[2]) if "=" in c else (c, "fit")) for c in a.collide] + [(c, "none") for c in a.no_collide], a.collision)
        if a.all_parts:
            (m.spec.get("asset") or {}).pop("parts", None)
        opts, name, to = options(m, {"name": a.name, "to": a.to and (a.to if a.to.startswith("$") else str(Path(a.to).expanduser().resolve())), "category": a.category, "kind": a.kind,
                                     "description": a.description, "up": a.up, "turn_deg": a.turn, "origin": a.origin, "detail": a.detail, "joints": a.joints})
        m.save_spec()
        print(f"making {name} with {json.dumps({k: v for k, v in opts.items() if k != 'machine'})}" + (f", in {to}" if to else ""), flush=True)
        r = export_asset(m, name, to, **opts, log=print)
    except ValueError as e:
        raise SystemExit(str(e)) from None
    print(f"{r['path']} · {' x '.join(map(str, r['size_m']))} m · seen: {r['seen']['faces']} faces · collides: {r['shapes']} shapes ({', '.join(f'{n} {k}' for k, n in r['how'].items())})"
          + (f" · from above within {r['above']['off_mm']} mm" if r["above"] else "") + "".join(f"\n  ! {w}" for w in r["warnings"]) + f"\n  world.assets: - {r['use']}")
    return 0
