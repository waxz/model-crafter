"""The URDF builder's saved configs: a robot.json made before for the same STEP, found and loaded instead of starting from nothing.

A config is a robot's whole definition (robot.json: links and their parts, joints, frames, tip, masses, the reference URDF and the
builders' options). It carries each part's name, volume and place ("refs"), so it fits the STEP on any machine: its parts are found
again. Looked for, in this order:

    beside the STEP       <file>.robot.json
    this repository       examples/*/robot.json
    robot-studio          $STUDIO_EXAMPLES/*/cad_robot.json, robot/*.model-crafter.json (what Export to Studio wrote)

find(model) lists those whose parts are in the STEP (KEPT of them at least), the best first. Model.load takes the first when the output
folder has no robot.json yet; the page (Export → Builder Config) loads any of them, or one by its path.
"""

from __future__ import annotations

import json
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
KEPT = 0.95


def _places(step: Path) -> list[tuple[str, Path]]:
    from model_crafter.export import studio_examples

    out = [("beside the STEP", f) for f in (step.with_suffix(".robot.json"), step.parent / f"{step.name}.robot.json") if f.is_file()]
    out += [("model-crafter's examples", f) for f in sorted((REPO / "examples").glob("*/robot.json"))]
    ws = studio_examples()
    if ws:
        out += [("robot-studio's examples", f) for f in sorted(ws.glob("*/cad_robot.json"))]
    return out


def read(path: Path) -> dict | None:
    """The config, or None when the file is not one."""
    try:
        s = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return s if isinstance(s, dict) and isinstance(s.get("links"), list) and s["links"] else None


def fit(s: dict, parts: list[dict]) -> tuple[int, int]:
    """(how many of the config's parts are in the STEP, how many it has); a config with no parts' identity fits none."""
    from model_crafter.model import remap_parts

    refs = {int(k): v for k, v in (s.get("refs") or {}).items()}
    return (len(remap_parts(refs, parts)[0]) if refs else 0), len(refs)


def row(path: Path, s: dict, parts: list[dict], where: str = "") -> dict:
    kept, n = fit(s, parts)
    moving = [L["joint"]["name"] for L in s["links"] if L.get("parent") and (L.get("joint") or {}).get("type", "revolute") != "fixed" and L.get("joint")]
    return {"path": str(path), "where": where, "name": s.get("name") or path.stem, "links": len(s["links"]), "joints": moving, "kept": kept, "parts": n,
            "reference": s.get("reference"), "build": s.get("build") or {}, "asset": (s.get("asset") or {}).get("name")}


def find(step: Path, parts: list[dict]) -> list[dict]:
    out = []
    for where, f in _places(Path(step)):
        s = read(f)
        if s:
            r = row(f, s, parts, where)
            if r["parts"] and r["kept"] >= KEPT * r["parts"] and (r["joints"] or s.get("asset")):   # (a machine's or an asset's may have no moving joint)
                out.append(r)
    return out


def load(model, path: Path, log=print) -> dict:
    """The config into the open robot (the robot.json before it kept beside it). -> its row, with the parts not found."""
    f = Path(path).expanduser()
    s = read(f)
    if s is None:
        raise ValueError(f"not a builder config (a robot.json: name, links): {f}")
    r = row(f, s, model.parts)
    if r["parts"] and not r["kept"]:
        raise ValueError(f"none of the config's {r['parts']} parts is in {model.step.name}: it is another assembly's")
    if model.spec_file.is_file():
        old = model.spec_file.with_name(f"robot.before-{time.strftime('%Y%m%d-%H%M%S')}.json")
        old.write_text(model.spec_file.read_text(encoding="utf-8"), encoding="utf-8")
        r["before"] = str(old)
    model.load_spec(f)
    model.save_spec()
    r["lost"] = list((model.remap_report or {}).get("lost") or [])
    log(f"the builder config {f.name}: {r['links']} links, {len(r['joints'])} moving joints, {r['kept']} of {r['parts']} parts found")
    return r
