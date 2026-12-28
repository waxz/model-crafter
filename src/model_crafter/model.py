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


def sub_of(group: str, depth: int = 1) -> str:
    """A part's sub-assembly: the level of its assembly path under the ones every part shares (`depth`: how many they share,
    1 for most files: the file's own top assembly; a file written again by SolidCraft wraps it in one more, "import")."""
    s = [x.strip() for x in (group or "").split("/") if x.strip()]
    return s[depth] if len(s) > depth else "(top)"


def shared_depth(parts: list[dict]) -> int:
    """How many leading levels of the assembly path every part (in an assembly) shares; at least 1."""
    paths = [[x.strip() for x in (p.get("group") or "").split("/") if x.strip()] for p in parts]
    paths = [q for q in paths if len(q) > 1] or paths
    if not paths:
        return 1
    n = 0
    while all(len(q) > n for q in paths) and len({q[n] for q in paths}) == 1:
        n += 1
    return max(1, n)


# ---------------------------------------------------------------- the parts' own masses
# A vendor's STEP is simplified: a bought part (a motor, a bearing) is a plain solid where the real one has a housing, windings, magnets
# and air; a printed part is solid where the print is walls and infill. Its volume times a density is then not its mass: a printed
# part takes a fill, a bought part its datasheet mass (spread over its shape: its inertia keeps its form).
CATEGORIES = {   # the words of a part's assembly path (its group) that say what it is
    "printed": ("3d_printed", "3d printed", "printed", "print"),
    "bought": ("purchase", "purchased", "bought", "standard", "vendor", "off-the-shelf", "ots"),
    "machined": ("metal", "machined", "sheet", "cnc"),
}


def part_category(p: dict) -> str | None:
    """printed, bought, machined or None, from the words in the part's group (the STEP's sub-assemblies, as the vendor sorted them)."""
    g = (p.get("group") or "").lower().replace("-", "_")
    for k, words in CATEGORIES.items():
        if any(w.replace("-", "_") in g for w in words):
            return k
    return "bought" if p.get("kind") == "motors" else None


BUILD_KEYS = {   # the URDF builder's options, kept in the robot's file (robot.json "build") so an export is made the same way again
    "engine": ("auto", "own", "solidcraft"), "detail": ("normal", "fine", "coarse", "full"), "collision": ("parts", "hull", "decompose"),
    "runner": ("none", "mujoco", "steel", "isaac"), "actuator": ("position", "pd_dc_motor", "mit"), "control": ("position", "mit"),
    "inertia": ("given", "parts"),   # links with a given inertial (the reference's): that one, or their parts weighed
}


def clean_build(b) -> dict:
    """{engine, detail, collision, runner, actuator, control, colors, chord, studio, workspace}: only known keys and values."""
    b = b if isinstance(b, dict) else {}
    out = {k: b[k] for k, ok in BUILD_KEYS.items() if b.get(k) in ok}
    if isinstance(b.get("colors"), bool):
        out["colors"] = b["colors"]
    try:
        if b.get("chord") not in (None, "") and 0 < float(b["chord"]) <= 5:
            out["chord"] = float(b["chord"])
    except (TypeError, ValueError):
        pass
    if isinstance(b.get("studio"), str) and b["studio"].strip():
        out["studio"] = b["studio"].strip()[:120]
    if isinstance(b.get("workspace"), str) and b["workspace"].strip():   # (the studio workspace, when not the default)
        out["workspace"] = b["workspace"].strip()[:500]
    return out


def clean_reference(r) -> str | None:
    """A reference URDF's path (the vendor's), kept as typed (~ allowed); None when none."""
    return r.strip()[:500] if isinstance(r, str) and r.strip() else None


def clean_part_mass(d, valid) -> dict:
    """{part id (str): {material?, fill? (0..1), kg?}}: a part's own material and fill, or its own mass."""
    out = {}
    for k, v in (d or {}).items():
        try:
            pid = int(k)
        except (TypeError, ValueError):
            continue
        if pid not in valid or not isinstance(v, dict):
            continue
        e = {}
        if v.get("kg") not in (None, "") and float(v["kg"]) > 0:
            e["kg"] = float(v["kg"])
        else:
            if v.get("material") in materials():
                e["material"] = v["material"]
            if v.get("fill") not in (None, "") and 0 < float(v["fill"]) < 1:
                e["fill"] = round(float(v["fill"]), 3)
        if e and v.get("est"):   # (an estimate from its kind, not a value typed or from a datasheet)
            e["est"] = True
        if e:
            out[str(pid)] = e
    return out


def part_mass_model(spec: dict):
    """f(link, part ids) -> (a density each, kg each or None): each part's material (its own, else its link's) times its fill, or its own
    mass. For urdf_builder.build / inertial."""
    rho, pm = materials(), spec.get("part_mass") or {}

    def f(L, ids):
        base = rho.get(L.get("material") or "", 2700.0)
        dens, kgs = [], []
        for i in ids:
            e = pm.get(str(i)) or {}
            dens.append(rho.get(e.get("material") or "", base) * float(e.get("fill") or 1.0))
            kgs.append(e.get("kg"))
        return dens, (kgs if any(kgs) else None)

    return f


def clean_correction(d):
    from model_crafter.calibrate import clean

    return clean(d) if isinstance(d, dict) else None


def clean_inertial(d):
    """A link's given inertial (the reference's, taken over): {mass kg, com_mm [3] (CAD, as built), I [[3x3]] kg m² about the com in the
    CAD's axes, from: where it came from}; None: from its parts."""
    if not isinstance(d, dict):
        return None
    try:
        m = float(d["mass"])
        c = [float(x) for x in d["com_mm"]]
        I = [[float(x) for x in r] for r in d["I"]]
    except (KeyError, TypeError, ValueError):
        return None
    if m <= 0 or len(c) != 3 or len(I) != 3 or any(len(r) != 3 for r in I):
        return None
    return {"mass": m, "com_mm": c, "I": I, "from": str(d.get("from") or "")[:200]}


def clean_frame(f):
    """A link's frame as the spec keeps it: {z, x} (each +x… -z, joint, -joint or three numbers), or None (the CAD's axes)."""
    if not isinstance(f, dict):
        return None
    out = {}
    for k in ("z", "x"):
        v = f.get(k)
        if isinstance(v, str) and v in ("+x", "-x", "+y", "-y", "+z", "-z", "joint", "-joint"):
            out[k] = v
        elif isinstance(v, (list, tuple)) and len(v) == 3 and any(abs(float(x)) > 1e-9 for x in v):
            out[k] = [float(x) for x in v]
    if not out:
        return None
    from model_crafter.frames import frame_matrix

    frame_matrix(out, {"axis": [0, 0, 1]})   # (raises when x and z are along each other)
    return out


def clean_tip(t, names) -> dict:
    """The end effector: {link (None: the end of the longest chain), point_mm (None: the link's origin), frame (None: the link's)}."""
    t = t if isinstance(t, dict) else {}
    pt = t.get("point_mm")
    return {"link": t.get("link") if t.get("link") in names else None,
            "point_mm": [float(x) for x in pt] if isinstance(pt, (list, tuple)) and len(pt) == 3 else None,
            "frame": clean_frame(t.get("frame"))}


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
        self.remap_report: dict | None = None
        self.config: dict | None = None   # (the builder config the robot was loaded from, configs.row)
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

    def step_colors(self, log=print) -> dict:
        """{part id: {"hex": "#rrggbb" | None, "faces": {face index: "#rrggbb"}}}: the STEP's colours (step_colors.py, in a process of
        its own, about 10 s; kept in the cache)."""
        cf = self.cache / "colors.json"
        if not cf.is_file():
            env = dict(os.environ)
            env["PYTHONPATH"] = os.pathsep.join([str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")])
            r = subprocess.run([sys.executable, "-m", "model_crafter.step_colors", str(self.step), str(self.cache / "parts.json"), str(cf)],
                               capture_output=True, text=True, env=env)
            if r.returncode != 0 or not cf.is_file():
                log(f"the STEP's colours not read: {(r.stdout + r.stderr).strip()[-300:]}")
                return {}
        return {int(k): {"hex": v.get("hex"), "faces": {int(f): h for f, h in (v.get("faces") or {}).items()}}
                for k, v in json.loads(cf.read_text())["parts"].items()}

    def exact_mass(self, log=print) -> dict:
        """{part id: (vol m^3, com m, I m^5 about the com)} at unit density, exact from the STEP's solids: the scan's (parts.json), or
        step_mass.py's for a scan made before (in a process of its own, ~30 s once; kept in the cache). {} when it cannot be read."""
        if getattr(self, "_exact", None) is not None:
            return self._exact
        rows = {int(p["id"]): p["exact"] for p in self.parts if p.get("exact")}
        if len(rows) < len(self.parts):
            mf = self.cache / "mass.json"
            if not mf.is_file():
                log("exact masses from the STEP's solids (once)")
                env = dict(os.environ)
                env["PYTHONPATH"] = os.pathsep.join([str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")])
                r = subprocess.run([sys.executable, "-m", "model_crafter.step_mass", str(self.step), str(self.cache / "parts.json"), str(mf)],
                                   capture_output=True, text=True, env=env)
                if r.returncode != 0 or not mf.is_file():
                    log(f"the exact masses not read (the meshes' are used): {(r.stdout + r.stderr).strip()[-300:]}")
                    self._exact = {}
                    return self._exact
            rows.update({int(k): v for k, v in json.loads(mf.read_text())["parts"].items() if int(k) not in rows})
        import numpy as np

        self._exact = {k: (v["vol_mm3"] * 1e-9, np.asarray(v["com_mm"], float) * 1e-3, np.asarray(v["I_mm5"], float) * 1e-15)
                       for k, v in rows.items() if v.get("vol_mm3", 0) > 0}
        return self._exact

    def load(self, log=print) -> None:
        self.cache.mkdir(parents=True, exist_ok=True)
        pj, mz = self.cache / "parts.json", self.cache / "meshes.npz"
        if not pj.is_file():
            log(f"reading the parts of {self.step.name} (a big assembly: a minute or two)")
            self._run(["scan", str(self.step), str(self.cache)], log)
        info = json.loads(pj.read_text(encoding="utf-8"))
        from model_crafter.step_parts import have_ocp
        if info["parts"] and any("path" not in q for q in info["parts"]) and have_ocp():   # (an older scan: no placements to edit by)
            log("reading the parts again: the assembly edits need each part's placement (once)")
            for f in (pj, mz, self.cache / "cylinders.json"):
                if f.exists():
                    f.unlink()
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
        self._exact = None   # (the exact masses: read again for this file)
        self.meshed = set(int(k[1:]) for k in np.load(mz).files if k[0] == "v")
        if not self.spec_file.is_file() and getattr(self, "spec_from", None):   # a start: a studio's cad_robot.json, or another robot.json
            self.load_spec(self.spec_from)
            self.save_spec()
        elif not self.spec_file.is_file():   # (a robot made before for this STEP: its builder config, not an empty robot)
            from model_crafter import configs

            found = configs.find(self.step, self.parts)
            if found:
                self.config = configs.load(self, Path(found[0]["path"]), log)
        self.load_spec()
        if self.spec_file.is_file():   # (the parts' identity written, so an edited file's parts are found again)
            self.save_spec()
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
        refs = {int(k): v for k, v in (s.get("refs") or {}).items()}
        src = s.get("source") or {}
        moved = None
        if refs and src.get("stamp") and src.get("stamp") != self.cache.name:   # another file, or the file edited: the parts found again
            moved, lost = remap_parts(refs, self.parts)
            self.remap_report = {"from": src.get("file"), "kept": len(moved), "lost": [refs[i]["name"] for i in lost],
                                 "renumbered": sum(1 for a, b in moved.items() if b != [a]), "split": sum(1 for b in moved.values() if len(b) > 1)}
        links = []
        for k, L in enumerate(s.get("links") or []):
            J = L.get("joint")
            if L.get("parent") and not J:
                J = new_joint(k)
            ids = [j for i in L.get("parts") or [] if int(i) in moved for j in moved[int(i)]] if moved is not None else [int(i) for i in L.get("parts") or []]
            links.append({"name": clean_name(L.get("name")), "parts": [i for i in ids if i in valid],
                          "material": L.get("material") or "aluminium 6061-T6", "mass_kg": L.get("mass_kg") or None,
                          "parent": L.get("parent") or None, "joint": ({**new_joint(k), **J} if L.get("parent") else None), "color": L.get("color") or None,
                          "frame": clean_frame(L.get("frame")), "inertial": clean_inertial(L.get("inertial")),
                          "correction": clean_correction(L.get("correction"))})
        colors = {}   # the colours bound to parts (by the person), carried over as the links' parts are
        for k, v in (s.get("colors") or {}).items():
            for j in (moved.get(int(k), []) if moved is not None else [int(k)]):
                if j in valid:
                    colors[str(j)] = v
        pmass = {}   # the parts' own masses, carried over as the colours are
        for k, v in (s.get("part_mass") or {}).items():
            for j in (moved.get(int(k), []) if moved is not None else [int(k)]):
                if j in valid:
                    pmass[str(j)] = v
        if links:
            self.spec = {"name": clean_name(s.get("name"), "robot"), "origin_mm": list(s.get("origin_mm") or [0, 0, 0]), "links": links, "colors": colors,
                         "part_mass": clean_part_mass(pmass, valid), "build": clean_build(s.get("build")), "reference": clean_reference(s.get("reference")),
                         "tip": clean_tip(s.get("tip"), {L["name"] for L in links})}
            if moved is not None:
                self.save_spec()

    def save_spec(self) -> None:
        self.out.mkdir(parents=True, exist_ok=True)
        tmp = self.spec_file.with_suffix(".tmp")
        used = ({i for L in self.spec["links"] for i in L["parts"]} | {int(k) for k in (self.spec.get("colors") or {})}
                | {int(k) for k in (self.spec.get("part_mass") or {})})
        out = {**self.spec, "source": {"file": str(self.step), "stamp": self.cache.name},   # the parts' identity: an edited file's are found again
               "refs": {str(p["id"]): {"name": p["name"], "vol_cm3": p["vol_cm3"], "bbox_mm": p["bbox_mm"]} for p in self.parts if p["id"] in used}}
        tmp.write_text(json.dumps(out, indent=1), encoding="utf-8")
        tmp.replace(self.spec_file)

    def save_spec_after_edit(self, deleted: list[int], moved: dict, replaced=()) -> list[str]:
        """Before an edited file is opened: the deleted parts out of their links, and the robot's record of the parts written with
        the moved ones where the edit put them (their meshes moved by the edit's matrices: exact boxes), still marked as of this
        file: the edited file's parts are then found again by name, volume and place. A link whose parts all moved by one matrix
        moved: its joint, inertia, correction, frame and the tool point on it go along. -> what was changed, and what needs a look."""
        from model_crafter.frames import chain_end

        gone, said = set(int(i) for i in deleted), []
        mats = {int(k): np.asarray(M, float) for k, M in moved.items()}
        touched = gone | set(mats) | {int(i) for i in replaced}
        tip = self.spec.get("tip") or {}
        end = tip.get("link") or chain_end(self.spec)
        for L in self.spec["links"]:
            left = [i for i in L["parts"] if i not in gone]
            Ms = [mats[i] for i in left if i in mats]
            if left and len(Ms) == len(left) and all(np.allclose(M, Ms[0], atol=1e-6) for M in Ms):
                was = dict(L.get("joint") or {})
                move_link(L, Ms[0])
                if not L.get("parent"):   # (the base: the robot's own frame with it)
                    self.spec["origin_mm"] = [round(float(x), 6) for x in Ms[0][:3, :3] @ np.asarray(self.spec.get("origin_mm") or [0, 0, 0], float) + Ms[0][:3, 3]]
                if L["name"] == end and tip:
                    if tip.get("point_mm"):
                        tip["point_mm"] = [round(float(x), 6) for x in Ms[0][:3, :3] @ np.asarray(tip["point_mm"], float) + Ms[0][:3, 3]]
                    tip["frame"] = _turn_frame(tip.get("frame"), Ms[0][:3, :3], was)
                said.append(f"{L['name']} moved with its joint" if L.get("parent") else f"{L['name']} moved")
                if len(left) == len(L["parts"]) and not any(int(i) in replaced for i in left):
                    continue
            elif Ms:
                said.append(f"{L['name']}: {len(Ms)} of its {len(left)} parts moved, its joint stays: check it")
            if L.get("inertial") and any(i in touched for i in L["parts"]):
                said.append(f"{L['name']}: its given inertia does not know its parts changed: weigh them (Create URDF → Inertia)")
        for L in self.spec["links"]:
            L["parts"] = [i for i in L["parts"] if i not in gone]
        used = {i for L in self.spec["links"] for i in L["parts"]}
        z = self.meshes()
        refs = {}
        for q in self.parts:
            if q["id"] not in used:
                continue
            bb = q["bbox_mm"]
            M = moved.get(str(q["id"])) or moved.get(q["id"])
            if M is not None and f"v{q['id']}" in z.files:
                v = z[f"v{q['id']}"].astype(float) * 1e3
                w = v @ np.asarray(M, float)[:3, :3].T + np.asarray(M, float)[:3, 3]
                bb = [round(float(x), 1) for x in (*w.min(0), *w.max(0))]
            refs[str(q["id"])] = {"name": q["name"], "vol_cm3": q["vol_cm3"], "bbox_mm": bb}
        out = {**self.spec, "source": {"file": str(self.step), "stamp": self.cache.name}, "refs": refs}
        tmp = self.spec_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(out, indent=1), encoding="utf-8")
        tmp.replace(self.spec_file)
        return said

    def link_volume_cm3(self, L: dict) -> float:
        return sum((self.part(i) or {}).get("vol_cm3", 0.0) for i in L["parts"])

    def link_mass(self, L: dict) -> float:
        if L.get("mass_kg"):
            return float(L["mass_kg"])
        return self.link_volume_cm3(L) * 1e-6 * materials().get(L.get("material") or "", 2700.0)


DEFAULT_COLOR = "#b4b9c3"


def part_colors(model: Model, spec: dict, step: dict | None = None) -> dict:
    """Each linked part's colours for the URDF: {part id: {"hex": its colour, "faces": {face index: colour}}}. A part's colour: the one
    bound to it (spec colors), else the STEP's, else its link's (a link's color), else DEFAULT_COLOR; its faces keep the STEP's own
    colours unless a colour is bound to the part (a bound colour covers the whole part)."""
    step = model.step_colors() if step is None else step
    bound = {int(k): v for k, v in (spec.get("colors") or {}).items()}
    out = {}
    for L in spec["links"]:
        for pid in L["parts"]:
            sc = step.get(pid) or {}
            if pid in bound:
                out[pid] = {"hex": bound[pid], "faces": {}}
            else:
                out[pid] = {"hex": sc.get("hex") or L.get("color") or DEFAULT_COLOR, "faces": dict(sc.get("faces") or {})}
    return out


def links_from_subs(model: Model, skip_small: bool = True) -> list[dict]:
    """One link a sub-assembly, in the file's order, each on the one before (an arm's chain); the base: a sub-assembly called so,
    else the first. The parts loose at the top level stay in no link."""
    subs, depth = [], shared_depth(model.parts)
    if all(sub_of(p.get("group", ""), depth) == "(top)" for p in model.parts):
        return links_from_parts(model)
    for p in model.parts:
        s = sub_of(p.get("group", ""), depth)
        if s != "(top)" and s not in subs:
            subs.append(s)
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
        L["parts"] = [p["id"] for p in model.parts if sub_of(p.get("group", ""), depth) == s and (not skip_small or p.get("kind") != "small")]
        if k:
            L["parent"] = links[-1]["name"]
        links.append(L)
    return links


NOT_A_PART = re.compile(r"work(ing)?[\W_]*(space|range|area|envelope)|\benvelope|reach[\W_]*(zone|envelope)", re.I)   # a maker's drawn reach, not a body


def links_from_parts(model: Model) -> list[dict]:
    """One link a part, for a flat file (no sub-assemblies: a maker's arm, each link one body): the base by its name, the others by the
    numbers in their names once what all names share is off (…_00_Link01_CAD: 1). A drawn working space stays in no link."""
    parts = [p for p in model.parts if p.get("kind") != "small" and not NOT_A_PART.search(p["name"])]
    if not 2 <= len(parts) <= 30:
        raise ValueError(f"the file has no sub-assemblies and {len(parts)} structural parts: put them into links by hand (select parts, New Link)")
    pre = os.path.commonprefix([p["name"] for p in parts])
    pre = re.match(r"(.*[\W_])?", pre, re.S).group()   # (whole words only: Link01, Link02 share no word)
    short = {p["id"]: p["name"][len(pre):] or p["name"] for p in parts}
    num = lambda p: int(m.group()) if (m := re.search(r"\d+", short[p["id"]])) else None   # noqa: E731
    base = next((p for p in parts if re.search("base", short[p["id"]], re.I)), None) or min(parts, key=lambda p: (num(p) is None, num(p) or 0))
    rest = [p for p in parts if p is not base]
    links, used = [], set()
    for k, p in enumerate([base] + sorted(rest, key=lambda p: (num(p) is None, num(p) or 0))):
        n = "base" if k == 0 else clean_name(short[p["id"]].lower())
        while n in used or (k and n == "base"):
            n += "_"
        used.add(n)
        L = new_link(k, n)
        L["parts"] = [p["id"]]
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


def move_link(L: dict, M) -> None:
    """A link carried by the rigid move M (4x4, mm: all its parts moved by it): its joint's axis and point, its given inertial, its
    correction and its frame go along. (Its children stay where they are, unless they are moved too.)"""
    from model_crafter import calibrate

    M = np.asarray(M, float)
    R = M[:3, :3]
    at = lambda p: [round(float(x), 6) for x in R @ np.asarray(p, float) + M[:3, 3]]   # noqa: E731
    L["frame"] = _turn_frame(L.get("frame"), R, L.get("joint"))
    if L.get("parent") and L.get("joint"):
        J = L["joint"]
        J["axis"], J["origin_mm"] = _turn(R, J.get("axis") or [0, 0, 1]), at(J.get("origin_mm") or [0, 0, 0])
    if L.get("inertial"):
        g = L["inertial"]
        L["inertial"] = {**g, "com_mm": at(g["com_mm"]), "I": [[float(x) for x in r] for r in R @ np.asarray(g["I"], float) @ R.T]}
    if L.get("correction"):
        L["correction"] = calibrate.turned(L["correction"], M)


def _turn(R, v) -> list[float]:
    """A direction turned; one the turn leaves as it is keeps its digits."""
    w = np.asarray(R, float) @ np.asarray(v, float)
    return [float(x) for x in v] if np.allclose(w, v, atol=1e-12) else [round(float(x), 12) for x in w]


def _turn_frame(f, R, joint=None):
    """A frame turned with its link (one along the joint follows the joint by itself; none: parallel to the robot's own). `joint`: as
    it was before the turn."""
    if not f or np.allclose(R, np.eye(3), atol=1e-12):
        return f
    from model_crafter.frames import frame_matrix

    F, along = frame_matrix(f, joint), lambda v: isinstance(v, str) and v.endswith("joint")   # noqa: E731
    return {k: f[k] if along(f.get(k)) else _turn(R, F[:, c]) for k, c in (("z", 2), ("x", 0))}


def remap_parts(refs: dict[int, dict], parts: list[dict]) -> tuple[dict[int, list[int]], list[int]]:
    """The parts of an edited (or re-exported) file found again: {old id: [new ids]}, and the old ids not found.
    One to one first: the same name, volume within 1 % and the box's middle within 5 % of the part's size (2 mm at least), the
    nearest; else a renamed part: volume within 0.5 % and its middle within 2 mm. Then a part split into several (a writer that puts
    each solid of a part apart, often under a generic name): the parts left inside its box whose volumes add up to its own (2 %).
    Largest parts first, each new part taken once."""
    moved, lost, taken = {}, [], set()
    mid = lambda bb: (np.asarray(bb[:3], float) + np.asarray(bb[3:], float)) / 2   # noqa: E731
    cand = [(q, mid(q["bbox_mm"])) for q in parts]
    order = sorted(refs.items(), key=lambda kv: -kv[1].get("vol_cm3", 0))
    for old, r in order:
        bb = np.asarray(r["bbox_mm"], float)
        size, c0, v0 = float(np.max(bb[3:] - bb[:3])), mid(bb), float(r.get("vol_cm3", 0))
        best = None
        for q, c in cand:
            if q["id"] in taken:
                continue
            d = float(np.linalg.norm(c - c0))
            dv = abs(q["vol_cm3"] - v0) / max(v0, 1e-9)
            named = q["name"] == r["name"]
            if (named and dv <= 0.01 and d <= max(2.0, 0.05 * size)) or (dv <= 0.005 and d <= 2.0):
                if best is None or (named and not best[2]) or (named == best[2] and d < best[1]):
                    best = (q["id"], d, named)
        if best is not None:
            moved[old] = [best[0]]
            taken.add(best[0])
    for old, r in order:   # split parts
        if old in moved:
            continue
        bb = np.asarray(r["bbox_mm"], float)
        v0, tol = float(r.get("vol_cm3", 0)), 1.0
        inside = [q for q, c in cand if q["id"] not in taken and np.all(np.asarray(q["bbox_mm"][:3]) >= bb[:3] - tol)
                  and np.all(np.asarray(q["bbox_mm"][3:]) <= bb[3:] + tol)]
        if inside and v0 > 0 and abs(sum(q["vol_cm3"] for q in inside) - v0) / v0 <= 0.02:
            moved[old] = [q["id"] for q in inside]
            taken.update(moved[old])
        else:
            lost.append(old)
    return moved, lost
