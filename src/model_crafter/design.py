"""The open STEP as a SolidCraft design (.sc), for the page's SolidCraft view: the editor opens a design in seconds, where it reads a
big STEP in minutes (the reBot: 20 s against 7.5 min; the design is made once by SolidCraft's command line, about 100 s).

    find(model)                    -> {"sc": path, "bodies": [...]} of the STEP open now, or None (solidcraft.prepare makes it)
    keep(model, sc, bodies)        the design as the page saved it, kept as that of the STEP open now
    placements(model, bodies)      -> {part id: its placement path in the design}, [parts not found there]
    ops(model, paths, change)      what was changed in the editor, as assembly edits (assembly_edit.py) of the open STEP
    bodies_after(...)              the design's bodies after them: how the next STEP version's parts are found in the same design

The page keeps the design open while the STEP goes from version to version: only what changed is sent (a STEP a changed part, a matrix
a moved one), and the parts of the new version, numbered anew, are found again by name, volume and place (solidcraft.match).
"""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import numpy as np

from model_crafter import solidcraft
from model_crafter.step_parts import write_atomic


def _files(model) -> tuple[Path, Path]:
    d = model.out / "design"
    return d / f"{model.step.stem}.sc", d / f"{model.step.stem}.json"


def find(model) -> dict | None:
    sc, meta = _files(model)
    if sc.is_file() and meta.is_file():
        m = json.loads(meta.read_text(encoding="utf-8"))
        if m.get("source") == str(model.step) and m.get("stamp") == solidcraft.stamp(model.step):
            return {"sc": sc, "bodies": m["bodies"]}
    m = solidcraft.prepared(model)
    return {"sc": model.out / "solidcraft" / "import.sc", "bodies": m["bodies"]} if m else None


def keep(model, src: Path, bodies: list[dict]) -> Path:
    sc, meta = _files(model)
    sc.parent.mkdir(parents=True, exist_ok=True)
    meta.unlink(missing_ok=True)
    shutil.move(str(src), str(sc))
    write_atomic(meta, json.dumps({"source": str(model.step), "stamp": solidcraft.stamp(model.step), "bodies": bodies}))
    return sc


def placements(model, bodies: list[dict]) -> tuple[dict, list[str]]:
    found, _warn = solidcraft.match(model.parts, bodies)
    return {i: list(x[1]) for i, x in found.items()}, [p["name"] for p in model.parts if p["id"] not in found]


def clean_bodies(bodies) -> list[dict]:
    """The parts as the FreeCAD view tells them, checked."""
    out = []
    for b in list(bodies or [])[:20000]:
        bb, vol, path = [float(v) for v in b["bbox"]], float(b["volume_mm3"]), [str(p)[:200] for p in b["path"]]
        if len(bb) != 6 or not path or not np.isfinite([*bb, vol]).all():
            raise ValueError("a part of the view has no box or no place")
        out.append({"name": str(b["name"])[:200], "path": path, "bbox": bb, "volume_mm3": vol})
    return out


def _inside(model, path) -> str:
    """A file the page uploaded (under the output folder's steps), nothing else."""
    p = Path(str(path or "")).resolve()
    if (model.out / "steps").resolve() not in p.parents or not p.is_file():
        raise ValueError("a changed part's file did not arrive: send it again")
    return str(p)


def ops(model, change: dict) -> list[dict]:
    """change: {"changed": [{id, step}], "moved": [{id, matrix 3x4 mm (the move, in the world)}], "deleted": [ids],
    "added": [{name, step, path, bbox, volume_mm3}]} -> the edits. A part both moved and reshaped comes as changed (its file has it in place)."""
    known = {p["id"] for p in model.parts}
    ids = [int(x["id"]) for k in ("changed", "moved") for x in change.get(k) or []] + [int(i) for i in change.get("deleted") or []]
    if len(set(ids)) != len(ids) or not set(ids) <= known:
        raise ValueError("the changed parts are not those of the open STEP: open the editor's view again")
    out: list[dict] = []
    if change.get("deleted"):
        out.append({"op": "delete", "ids": [int(i) for i in change["deleted"]]})
    groups: list[tuple[np.ndarray, list[int]]] = []   # (parts moved together: one move, so a whole sub-assembly or link goes as one)
    for x in change.get("moved") or []:
        M = np.asarray(x["matrix"], float)
        if M.shape != (3, 4) or not np.isfinite(M).all():
            raise ValueError("a move's matrix is 3x4")
        for G, members in groups:
            if np.allclose(G, M, atol=1e-6):
                members.append(int(x["id"]))
                break
        else:
            groups.append((M, [int(x["id"])]))
    out += [{"op": "move", "ids": m, "matrix": G.tolist()} for G, m in groups]
    if change.get("changed"):
        out.append({"op": "reshape", "files": {str(int(x["id"])): _inside(model, x["step"]) for x in change["changed"]}})
    out += [{"op": "insert", "step": _inside(model, x["step"]), "name": str(x.get("name") or "new part")[:120]} for x in change.get("added") or []]
    return out


def bodies_after(model, bodies: list[dict], paths: dict, change: dict, res: dict) -> list[dict]:
    """model: as it was before the edit; res: what assembly_edit said it did."""
    at = {tuple(p): i for i, p in paths.items()}
    gone = {int(i) for i in res.get("deleted") or []}
    now = {int(i): v for i, v in (res.get("now") or {}).items()}
    moved = {int(i): np.asarray(M, float) for i, M in (res.get("moved") or {}).items()}
    z, out, done = model.meshes(), [], set()
    for b in bodies:
        i = at.get(tuple(b["path"]))
        if i in gone:
            continue
        if i not in now and i not in moved:
            out.append(b)
            continue
        if i in done:   # (the part's bodies as one: its box and volume are the part's)
            continue
        done.add(i)
        q = model.part(i)
        if i in now:
            bb, vol = now[i]["bbox_mm"], now[i]["vol_cm3"] * 1e3
        else:
            M, vol, bb = moved[i], q["vol_cm3"] * 1e3, q["bbox_mm"]
            v = z[f"v{i}"].astype(float) * 1e3 if f"v{i}" in z.files else np.array([[bb[a], bb[b_], bb[c]] for a in (0, 3) for b_ in (1, 4) for c in (2, 5)], float)
            w = v @ M[:3, :3].T + M[:3, 3]
            bb = [*w.min(0), *w.max(0)]
        out.append({"name": q["name"], "path": list(b["path"]), "bbox": [float(x) for x in bb], "volume_mm3": float(vol)})
    for x in change.get("added") or []:
        out.append({"name": str(x.get("name") or "new part")[:120], "path": list(x["path"]), "bbox": [float(v) for v in x["bbox"]], "volume_mm3": float(x["volume_mm3"])})
    return out
