"""A STEP file and the robot made from it.

    Model(step, out)          the file's parts read and meshed once (step_parts, in processes of their own: a big
                              assembly takes a few minutes the first time), kept in <out>/cache/<file>-<mtime>/
    model.load(log)           read, mesh, open
    model.axes(min_d, small)  the assembly's bores and shafts, coaxial faces of several parts as one line (step_parts.group_axes)
    model.spec / save_spec()  the robot: links (the parts of each), joints, masses, as robot-studio's cad_robot.json has it, in
                              <out>/robot.json (a studio's cad_robot.json can be read too)
    links_from_subs(model)    a first guess: one link a sub-assembly, each on the one before

The spec: {name, origin_mm, links: [{name, parts: [part ids], material, mass_kg, parent, joint: {name, type, axis, origin_mm, lower,
upper, effort, velocity}}]}; angles in degrees, lengths in mm, the CAD's frame (z up as drawn).
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

JOINT_TYPES = ("revolute", "continuous", "prismatic", "fixed")


def materials() -> dict:
    """{name: density kg/m³}: the studio's material table."""
    from model_crafter.materials import MATERIALS

    return {k: float(v["rho"]) for k, v in MATERIALS.items()}


def new_joint(k: int) -> dict:
    return {"name": f"j{k}", "type": "revolute", "axis": [0.0, 0.0, 1.0], "origin_mm": [0.0, 0.0, 0.0], "lower": -180.0, "upper": 180.0,
            "effort": 10.0, "velocity": 3.0}


def new_link(k: int, name: str | None = None) -> dict:
    return {"name": name or ("base" if k == 0 else f"link{k}"), "parts": [], "material": "aluminium 6061-T6", "mass_kg": None,
            "parent": None, "joint": None if k == 0 else new_joint(k)}


def sub_of(group: str) -> str:
    """A part's sub-assembly: the second level of its assembly path ("(top)": a part loose at the top)."""
    s = [x.strip() for x in (group or "").split("/") if x.strip()]
    return s[1] if len(s) > 1 else "(top)"


def clean_name(s, default="link") -> str:
    return re.sub(r"[^\w-]", "_", str(s or default)).strip("_")[:40] or default


class Model:
    def __init__(self, step: Path, out: Path):
        self.step = Path(step).expanduser().resolve()
        self.out = Path(out).expanduser().resolve()
        if not self.step.is_file():
            raise FileNotFoundError(self.step)
        stem = re.sub(r"[^\w\-.]", "_", self.step.stem)[:60]
        self.cache = self.out / "cache" / f"{stem}-{int(self.step.stat().st_mtime)}"
        self.info: dict | None = None
        self.parts: list[dict] = []
        self.spec: dict = {"name": clean_name(self.step.stem.split("_v")[0].lower(), "robot"), "origin_mm": [0.0, 0.0, 0.0], "links": [new_link(0)]}
        self._axes_faces = None

    # ---------- the parts ----------
    def _run(self, args: list[str], log) -> None:
        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join([str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")])   # (this package's src)
        p = subprocess.Popen([sys.executable, "-u", "-m", "model_crafter.step_parts", *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, env=env)
        tail = []
        for line in p.stdout:
            line = line.rstrip()
            tail = (tail + [line])[-20:]
            log(line)
        if p.wait() != 0:
            raise RuntimeError("reading the STEP failed: " + " | ".join(tail[-5:]))

    def load(self, log=print) -> None:
        self.cache.mkdir(parents=True, exist_ok=True)
        pj, mz = self.cache / "parts.json", self.cache / "meshes.npz"
        if not pj.is_file():
            log(f"reading the parts of {self.step.name} (a big assembly: a minute or two)")
            self._run(["scan", str(self.step), str(self.cache)], log)
        info = json.loads(pj.read_text(encoding="utf-8"))
        meshed = set(int(k[1:]) for k in np.load(mz).files if k[0] == "v") if mz.is_file() else set()
        todo = [p["id"] for p in info["parts"] if p["id"] not in meshed]
        if todo and not (mz.is_file() and len(meshed) >= len(info["parts"]) * 0.98):
            log(f"meshing {len(todo)} parts")
            self._run(["mesh", str(self.step), str(self.cache), "--ids", ",".join(map(str, todo)),
                       "--workers", str(max(1, min(4, (os.cpu_count() or 2) // 2)))], log)
        self.info = json.loads(pj.read_text(encoding="utf-8"))
        self.parts = self.info["parts"]
        self.meshed = set(int(k[1:]) for k in np.load(mz).files if k[0] == "v")
        if not self.spec_file.is_file() and getattr(self, "spec_from", None):   # a start: a studio's cad_robot.json, or another robot.json
            self.load_spec(self.spec_from)
            self.save_spec()
        self.load_spec()
        log(f"{len(self.parts)} parts, {len(self.meshed)} meshed")

    def part(self, pid: int) -> dict | None:
        return next((p for p in self.parts if p["id"] == pid), None)

    def meshes(self):
        return np.load(self.cache / "meshes.npz")

    # ---------- the axes ----------
    def axes(self, min_d_mm: float = 4.0, small: bool = False) -> list[dict]:
        from model_crafter import step_parts as sp

        cf = self.cache / "cylinders.json"
        if self._axes_faces is None:
            if not cf.is_file() or cf.stat().st_mtime < (self.cache / "meshes.npz").stat().st_mtime:
                cf.write_text(json.dumps(sp.cylinder_faces(self.info, self.meshes())), encoding="utf-8")
            self._axes_faces = json.loads(cf.read_text(encoding="utf-8"))
        return [{**a, "i": i} for i, a in enumerate(sp.group_axes(self._axes_faces, min_d_mm, small))]

    # ---------- the robot ----------
    @property
    def spec_file(self) -> Path:
        return self.out / "robot.json"

    def load_spec(self, path: Path | None = None) -> None:
        f = Path(path) if path else self.spec_file
        if not f.is_file():
            return
        s = json.loads(f.read_text(encoding="utf-8"))
        valid = {p["id"] for p in self.parts}
        links = []
        for k, L in enumerate(s.get("links") or []):
            J = L.get("joint")
            if L.get("parent") and not J:
                J = new_joint(k)
            links.append({"name": clean_name(L.get("name")), "parts": [int(i) for i in L.get("parts") or [] if int(i) in valid],
                          "material": L.get("material") or "aluminium 6061-T6", "mass_kg": L.get("mass_kg") or None,
                          "parent": L.get("parent") or None, "joint": ({**new_joint(k), **J} if L.get("parent") else None)})
        if links:
            self.spec = {"name": clean_name(s.get("name"), "robot"), "origin_mm": list(s.get("origin_mm") or [0, 0, 0]), "links": links}

    def save_spec(self) -> None:
        self.out.mkdir(parents=True, exist_ok=True)
        tmp = self.spec_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.spec, indent=1), encoding="utf-8")
        tmp.replace(self.spec_file)

    def link_volume_cm3(self, L: dict) -> float:
        return sum((self.part(i) or {}).get("vol_cm3", 0.0) for i in L["parts"])

    def link_mass(self, L: dict) -> float:
        if L.get("mass_kg"):
            return float(L["mass_kg"])
        return self.link_volume_cm3(L) * 1e-6 * materials().get(L.get("material") or "", 2700.0)


def links_from_subs(model: Model, skip_small: bool = True) -> list[dict]:
    """One link a sub-assembly, in the file's order, each on the one before (an arm's chain); the base: a sub-assembly called so,
    else the first. The parts loose at the top level stay in no link."""
    subs = []
    for p in model.parts:
        s = sub_of(p.get("group", ""))
        if s != "(top)" and s not in subs:
            subs.append(s)
    if not subs:
        raise ValueError("the file has no sub-assemblies: put the parts into links by hand")
    bi = next((i for i, s in enumerate(subs) if re.search("base", s, re.I)), 0)
    rest = [s for i, s in enumerate(subs) if i != bi]
    num = lambda s: int(re.search(r"\d+", s).group()) if re.search(r"\d+", s) else None   # noqa: E731
    order = [subs[bi]] + sorted([s for s in rest if num(s) is not None], key=num) + [s for s in rest if num(s) is None]
    links, used = [], set()
    for k, s in enumerate(order):
        n = "base" if k == 0 else clean_name(s.lower())
        while n in used or (k and n == "base"):
            n += "_"
        used.add(n)
        L = new_link(k, n)
        L["parts"] = [p["id"] for p in model.parts if sub_of(p.get("group", "")) == s and (not skip_small or p.get("kind") != "small")]
        if k:
            L["parent"] = links[-1]["name"]
        links.append(L)
    return links


def axis_through_parts(axes: list[dict], link: dict, parent: dict | None) -> list[dict]:
    """The detected axes ranked for a joint: through this link's and its parent's parts first, then by their faces' area."""
    mine, par = set(link["parts"]), set(parent["parts"] if parent else [])

    def score(a):
        m, p = sum(i in mine for i in a["parts"]), sum(i in par for i in a["parts"])
        return (m > 0 and p > 0, m + p, a["area_mm2"])
    return sorted(axes, key=score, reverse=True)


def auto_joints(model: Model, axes: list[dict]) -> list[str]:
    """Each joint on the detected axis that goes through both its link's and its parent's parts (the most faces first): a motor, its
    bearing and the next link's bore share one. A joint with no such axis is left as it is. -> what was set, one line a joint."""
    said = []
    by = {L["name"]: L for L in model.spec["links"]}
    for L in model.spec["links"]:
        if not L.get("parent") or not L.get("joint") or L["parent"] not in by:
            continue
        mine, par = set(L["parts"]), set(by[L["parent"]]["parts"])
        both = [a for a in axes if any(i in mine for i in a["parts"]) and any(i in par for i in a["parts"])]
        if not both:
            said.append(f"{L['joint']['name']}: no axis through both {L['parent']} and {L['name']}: left as it was")
            continue
        a = max(both, key=lambda a: a["area_mm2"])
        L["joint"]["axis"] = [float(x) for x in a["axis"]]
        L["joint"]["origin_mm"] = [float(x) for x in a["origin_mm"]]
        said.append(f"{L['joint']['name']}: Ø {a['diameters_mm'][-1]} mm along {a['along'] or a['axis']} through {a['origin_mm']}")
    return said
