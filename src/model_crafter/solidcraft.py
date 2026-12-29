"""The URDF made by SolidCraft (https://github.com/tangency-labs/solidcraft, MIT or Apache-2.0) from the same STEP, driven by its
command line (solidcraft-cli, no window): exact solids, so exact masses and inertias.

    cli()                                  the solidcraft-cli to use: $SOLIDCRAFT_CLI, this repository's vendor/solidcraft-cli
                                           (python tools/get_solidcraft.py --cli), or one on PATH; None when there is none
    prepare(model, log)                    the STEP read by SolidCraft once (a few minutes the first time, seconds after: its own cache),
                                           saved as a design, with every body's placement and box: <out>/solidcraft/import.*
    match(parts, bodies)                   our parts (step_parts' scan) to SolidCraft's placements, by their boxes
    script(spec, imp, leaves, rho)         the commands that make the robot: one component a link, the parts moved into it where they
                                           are, the rest deleted, one material a link, the joints as built at their axes, the URDF out
    build(model, spec, work, chord, log)   all of it -> the URDF's path

SolidCraft writes one URDF link a part placement (fixed to its robot link's), its root `base_link` empty with the base hung on it.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

_READING = threading.Lock()   # one reading of a STEP at a time (3.6 GB on the reBot)
PREFIX = "L_"   # the links' components (kept apart from the file's own components' names)


def cli() -> str | None:
    env = os.environ.get("SOLIDCRAFT_CLI")
    if env and Path(env).is_file():
        return env
    repo = Path(__file__).resolve().parents[2] / "vendor" / "solidcraft-cli" / "solidcraft-cli"   # (python tools/get_solidcraft.py --cli)
    if repo.is_file():
        return str(repo)
    return shutil.which("solidcraft-cli")


def run(commands: list[dict], work: Path, log=print, in_design: Path | None = None, save: Path | None = None, timeout: float = 1800) -> list:
    """The commands run by solidcraft-cli; their results. A failing step stops it: the error is raised with the step named."""
    exe = cli()
    if not exe:
        raise RuntimeError("SolidCraft's command line is not installed: python tools/get_solidcraft.py --cli")
    work.mkdir(parents=True, exist_ok=True)
    sf, out = work / "script.json", work / "results.json"
    sf.write_text(json.dumps({"commands": commands}, indent=1), encoding="utf-8")
    if out.exists():
        out.unlink()
    args = [exe, "run", str(sf), "--results", "--json-out", str(out)] + (["--in", str(in_design)] if in_design else []) + (["--save", str(save)] if save else [])
    t0 = time.time()
    p = subprocess.run(args, capture_output=True, text=True, timeout=timeout, cwd=str(work))
    res = json.loads(out.read_text(encoding="utf-8")) if out.is_file() else None
    if isinstance(res, dict) and res.get("error"):
        e = res["error"]
        raise RuntimeError(f"SolidCraft: step {e.get('step')} ({e.get('command')}): {e.get('error')}")
    if p.returncode != 0 or res is None:
        tail = [ln for ln in (p.stderr or "").splitlines() if "warning: solid" not in ln][-6:]
        raise RuntimeError(f"SolidCraft exited {p.returncode}: " + " | ".join(tail))
    log(f"SolidCraft: {len(commands)} commands in {time.time() - t0:.0f} s")
    return res if isinstance(res, list) else res.get("results", [])


def prepare(model, log=print) -> dict:
    """The STEP read by SolidCraft and saved as a design; every body's name, box and placement path, the import's component."""
    with _READING:
        return prepared(model) or _prepare(model, log)


def stamp(step: Path) -> str:
    return f"{step.stat().st_size}-{int(step.stat().st_mtime)}"


def prepared(model) -> dict | None:
    """What prepare() kept, if it is of the STEP open now."""
    design, meta = model.out / "solidcraft" / "import.sc", model.out / "solidcraft" / "import.json"
    if design.is_file() and meta.is_file():
        m = json.loads(meta.read_text(encoding="utf-8"))
        if m.get("source") == str(model.step) and m.get("stamp") == stamp(model.step):
            return m
    return None


def _prepare(model, log=print) -> dict:
    work = model.out / "solidcraft"
    design, meta, sha = work / "import.sc", work / "import.json", stamp(model.step)
    log("SolidCraft is reading the STEP (a few minutes the first time)")
    meta.unlink(missing_ok=True)   # (it says whose design import.sc is: gone before that is written over, back when all of it is there)
    r = run([{"command": "file.insert_step", "params": {"path": str(model.step), "names": "product"}}], work / "import_run", log, save=design)
    ins = r[0]
    n = lambda x: len(x) if isinstance(x, list) else x   # noqa: E731
    log(f"SolidCraft read {n(ins.get('bodies'))} bodies, {n(ins.get('subcomponents'))} sub-assemblies ({n(ins.get('warnings'))} warnings)")
    r2 = run([{"command": "occurrence.properties", "params": {"occurrence": ins["occurrence"]}}], work / "import_run", log, in_design=design)
    bodies = [{"name": b["name"], "path": b["path"], "bbox": [*b["bbox"]["min"], *b["bbox"]["max"]], "volume_mm3": b.get("volume_mm3"),
               "material": b.get("material")} for b in r2[0]["bodies"]]
    m = {"source": str(model.step), "stamp": sha, "component": ins["component"], "occurrence": ins["occurrence"], "bodies": bodies}
    write_atomic(meta, json.dumps(m))
    return m


def match(parts: list[dict], bodies: list[dict]) -> tuple[dict, list[str]]:
    """{part id: (leaf placement id, its path, its bodies' names)}: each of our parts to the SolidCraft placement that is the same
    part. Both read the same file: the name (SolidCraft's, without its copy number), the volume (both exact) and the box (ours can
    be up to a millimetre or two looser: OpenCascade's boxes keep a margin) decide; a placement of several bodies counts as one."""
    leaves: dict[tuple, dict] = {}   # (by the whole path: a sub-assembly placed twice shows the same placement ids twice)
    for b in bodies:
        leaf = tuple(b["path"])
        x = leaves.setdefault(leaf, {"path": b["path"], "names": [], "lo": np.full(3, np.inf), "hi": np.full(3, -np.inf), "vol": 0.0})
        x["names"].append(b["name"])
        x["lo"] = np.minimum(x["lo"], b["bbox"][:3])
        x["hi"] = np.maximum(x["hi"], b["bbox"][3:])
        x["vol"] += float(b.get("volume_mm3") or 0.0)
    base = lambda n: n.split(" (")[0]   # noqa: E731  ("AXK5578 (12)": a copy's name)
    out, warn, taken = {}, [], set()
    for p in sorted(parts, key=lambda p: -p.get("vol_cm3", 0)):
        bb = np.asarray(p["bbox_mm"], float)
        size = float(np.max(bb[3:] - bb[:3]))
        vol = float(p.get("vol_cm3", 0)) * 1e3
        best, why = None, ""
        for leaf, x in leaves.items():
            if leaf in taken:
                continue
            d = float(np.abs(np.r_[x["lo"], x["hi"]] - bb).max())
            dc = float(np.linalg.norm((x["lo"] + x["hi"]) / 2 - (bb[:3] + bb[3:]) / 2))   # the boxes' middles
            named = any(base(n) == p["name"] for n in x["names"])
            dv = max(abs(x["vol"] - vol) - 0.5, 0.0) / max(vol, 1e-9) if vol > 0 else 0.0   # (ours is rounded to 1 mm³)
            ok = ((named and d <= max(2.0, 0.05 * size) and dv <= 0.03) or (named and dv <= 0.005 and dc <= 0.5 * size)
                  or (d <= 0.5 and dv <= 0.01))
            d = min(d, dc)
            if ok and (best is None or (not best[2] and named) or (best[2] == named and d < best[1])):
                best = (leaf, d, named)
            elif best is None:
                why = f"nearest box {d:.2f} mm off, volume {dv * 100:.1f} % off" if not why or d < float(why.split()[2]) else why
        if best is None:
            warn.append(f"{p['name']} (part {p['id']}): not found in SolidCraft's reading of the file ({why}): left out")
            continue
        taken.add(best[0])
        out[p["id"]] = (best[0][-1], leaves[best[0]]["path"], leaves[best[0]]["names"])
    return out, warn


def script(spec: dict, imp: dict, found: dict, rho: dict, chord: float, urdf: Path, volumes: dict) -> tuple[list[dict], list[str]]:
    """The commands: unlock the import, a component a link (the base grounded), each link's parts moved into it where they are, the
    import (and the parts in no link) deleted, a material a link (its density, or the typed mass over the link's volume), the joints
    as built at their axes and points, their limits and drives, then the URDF."""
    warn, cmds = [], [{"command": "component.unlock", "params": {"component": imp["component"]}}]
    links = spec["links"]
    for k, L in enumerate(links):
        cmds.append({"command": "component.create", "params": {"name": PREFIX + L["name"], "parent": 0, "activate": False}})
    names_link: dict[str, str] = {}
    dens = {L["name"]: (L.get("mass_kg"), L.get("material")) for L in links}
    for L in links:
        paths = [found[pid][1] for pid in L["parts"] if pid in found]
        if paths:
            cmds.append({"command": "browser.reparent", "params": {"occurrences": paths, "component": PREFIX + L["name"]}})
        for pid in L["parts"]:
            if pid not in found:
                continue
            leaf, path, names = found[pid]
            for n in names:
                if names_link.get(n, L["name"]) != L["name"] and dens[names_link[n]] != dens[L["name"]]:
                    warn.append(f"{n} is one part definition placed in {names_link[n]} and {L['name']}: it takes {L['name']}'s material")
                names_link[n] = L["name"]
    # the placements in no link: moved into a component of their own, deleted with it (the import itself stays: the parts'
    # definitions live in it; its sub-assemblies left empty become massless links fixed to the base)
    used = {found[pid][0] for L in links for pid in L["parts"] if pid in found}
    leaves = {}
    for b in imp["bodies"]:
        leaves.setdefault(b["path"][-1], b["path"])
    unused = [(leaf, path) for leaf, path in leaves.items() if leaf not in used]
    if unused:
        cmds.append({"command": "component.create", "params": {"name": PREFIX + "not_used", "parent": 0, "activate": False}})
        cmds.append({"command": "browser.reparent", "params": {"occurrences": [path for _, path in unused], "component": PREFIX + "not_used"}})
        cmds.append({"command": "component.delete", "params": {"component": PREFIX + "not_used"}})
    cmds.append({"command": "occurrence.ground", "params": {"occurrence": f"{PREFIX}{links[0]['name']}:1", "grounded": True}})
    for L in links:
        bodies = sorted({n for pid in L["parts"] if pid in found for n in found[pid][2]})
        if not bodies:
            continue
        if L.get("mass_kg"):
            vol = volumes.get(L["name"], 0.0)
            density = float(L["mass_kg"]) / (vol * 1e-3) if vol > 0 else 2.7   # kg over cm³ -> g/cm³
        else:
            density = rho.get(L.get("material") or "", 2700.0) / 1000.0
        mname = f"robot_{L['name']}"
        cmds.append({"command": "material.create", "params": {"name": mname, "density_g_cm3": round(max(density, 1e-6), 6)}})
        cmds.append({"command": "material.assign", "params": {"bodies": bodies, "material": mname}})
    for L in links:
        J = L.get("joint")
        if not L.get("parent") or not J:
            continue
        a, b = f"{PREFIX}{L['parent']}:1", f"{PREFIX}{L['name']}:1"
        kind = {"revolute": "revolute", "continuous": "revolute", "prismatic": "slider", "fixed": "rigid"}[J.get("type", "revolute")]
        p = {"type": kind, "a": a, "b": b, "name": J["name"],
             "at": {"occurrence": b, "point": [float(x) for x in J["origin_mm"]], "z": [float(x) for x in J["axis"]]}}
        if J.get("type") in ("revolute", "prismatic"):
            p["limits"] = [[float(J["lower"]), float(J["upper"])]]
        cmds.append({"command": "joint.as_built", "params": p})
        if kind != "rigid":
            cmds.append({"command": "joint.dynamics", "params": {"joint": J["name"], "effort": float(J.get("effort") or 10), "velocity": float(J.get("velocity") or 3)}})
    cmds.append({"command": "file.export_urdf", "params": {"path": str(urdf), "chord": float(chord), "effort": 10, "velocity": 3}})
    return cmds, warn


def build(model, spec: dict, work: Path, chord: float = 0.1, log=print) -> dict:
    """The robot made by SolidCraft into `work` -> {urdf, warnings}."""
    from model_crafter.model import materials

    imp = prepare(model, log)
    used = [model.part(i) for L in spec["links"] for i in L["parts"]]
    found, warn = match([p for p in used if p], imp["bodies"])
    if not found:
        raise RuntimeError("no part could be matched to SolidCraft's reading of the file")
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    urdf = work / "urdf" / f"{spec['name']}.urdf"
    urdf.parent.mkdir()
    volumes = {L["name"]: model.link_volume_cm3(L) for L in spec["links"]}
    cmds, w2 = script(spec, imp, found, materials(), chord, urdf, volumes)
    res = run(cmds, work, log, in_design=model.out / "solidcraft" / "import.sc", save=work / f"{spec['name']}.sc")
    exp = res[-1] if res else {}
    w3 = [w for w in exp.get("warnings") or [] if "smallest angle" not in w and "reaches the 25" not in w]
    import xml.etree.ElementTree as ET

    tree = ET.parse(urdf)
    tree.getroot().set("name", spec["name"])
    tree.write(urdf, encoding="unicode", xml_declaration=True)
    return {"urdf": str(urdf), "warnings": warn + w2 + w3[:20], "design": str(work / f"{spec['name']}.sc"), "matched": len(found), "parts": len(used)}
