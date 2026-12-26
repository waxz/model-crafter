"""Create and validate the URDF, then write a robot folder (a robot-studio project).

    export(model, engine, runner, chord, collision, log)   engine: "auto" (SolidCraft when its command line is installed, else the
                                                           own), "solidcraft" or "own" -> {engine, urdf, validation, ...}
    own engine: urdf_builder: masses and inertias from the parts' meshes (a material's density, or a typed mass), one URDF link a
                robot link (its parts' meshes merged), collision hulls
    SolidCraft: solidcraft.build: exact solids, one URDF link a part placement fixed to its robot link
    validate(urdf)                                         the checks below -> {checks: [{check, ok, detail}], ok, compiled_mass_kg}

The robot folder: <out>/robot/<name>.urdf (+ meshes), <name>.yaml (a robotnode config: joints, tip, drives from the efforts,
runner.kind), <out>/project.yaml. robot-studio opens it (python -m worldstudio <out>) and moves it in MuJoCo, Steel or Isaac Sim.
"""
from __future__ import annotations

import math
import re
import shutil
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

FULL_EFFORT_AT = {"revolute": math.radians(6.0), "continuous": math.radians(6.0), "prismatic": 0.002}   # the drives: full effort here
DAMPING_RATIO = 0.06


def _name(s) -> str:
    return re.sub(r"[^\w-]", "_", str(s or "robot")).strip("_")[:50] or "robot"


# ---------------------------------------------------------------- the definition
def check_spec(spec: dict) -> None:
    from model_crafter import urdf_builder as ub

    ub.check({**spec, "links": [{**L, "parent": L.get("parent") or None} for L in spec["links"]]})
    if not any(L.get("parent") and (L.get("joint") or {}).get("type", "revolute") != "fixed" for L in spec["links"]):
        raise ValueError("no moving joint: give a link a revolute, continuous or prismatic joint")
    empty = [L["name"] for L in spec["links"] if not L["parts"]]
    if empty:
        raise ValueError(f"links with no parts: {', '.join(empty)} (add parts, or remove the links)")


def engine_for(choice: str) -> str:
    from model_crafter import solidcraft

    if choice == "auto":
        return "solidcraft" if solidcraft.cli() else "own"
    if choice == "solidcraft" and not solidcraft.cli():
        raise RuntimeError("SolidCraft's command line is not installed (python tools/get_solidcraft.py --cli): choose the own engine")
    if choice not in ("solidcraft", "own"):
        raise ValueError("engine: auto | solidcraft | own")
    return choice


def own_build(model, spec: dict, work: Path, collision: str = "parts") -> dict:
    from model_crafter import urdf_builder as ub
    from model_crafter.model import materials

    spec = {**spec, "name": _name(spec.get("name")),
            "links": [{**L, "name": ub._name(L["name"]), "parent": ub._name(L["parent"]) if L.get("parent") else None} for L in spec["links"]]}
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    res = ub.build(spec, model.meshes(), model.parts, work, {k: {"rho": v} for k, v in materials().items()}, collision=collision)
    return {"urdf": res["urdf"], "warnings": res.get("warnings", []), "links": res.get("links")}


# ---------------------------------------------------------------- the checks
def urdf_robot(urdf: Path) -> dict:
    """{joints: the moving ones [(name, type, effort)], tip: the end of the longest chain}."""
    root = ET.parse(urdf).getroot()
    parent = {j.find("child").get("link"): j.find("parent").get("link") for j in root.findall("joint")}
    depth = {}
    for ln in (x.get("name") for x in root.findall("link")):
        d, n = 0, ln
        while n in parent and d < 1000:
            n, d = parent[n], d + 1
        depth[ln] = d
    moving = []
    for j in root.findall("joint"):
        if j.get("type") in ("revolute", "continuous", "prismatic"):
            lim = j.find("limit")
            moving.append((j.get("name"), j.get("type"), float(lim.get("effort", 10)) if lim is not None else 10.0))
    return {"joints": moving, "tip": max(depth, key=lambda n: depth[n]) if depth else ""}


def _world_links(root) -> set:
    """The root and every link fixed to it through fixed joints: MuJoCo fuses them into the world."""
    kids = {j.find("child").get("link") for j in root.findall("joint")}
    fixed_to: dict = {}
    for j in root.findall("joint"):
        if j.get("type") == "fixed":
            fixed_to.setdefault(j.find("parent").get("link"), []).append(j.find("child").get("link"))
    world = {ln.get("name") for ln in root.findall("link") if ln.get("name") not in kids}
    todo = list(world)
    while todo:
        for c in fixed_to.get(todo.pop(), []):
            if c not in world:
                world.add(c)
                todo.append(c)
    return world


def validate(urdf: Path) -> dict:
    """The URDF checked: moving joints; mesh files there; masses above 0; physical inertias (positive, triangle inequality); limits in
    order; Pinocchio loads it; MuJoCo compiles it and its compiled mass is the URDF's moving links' (MuJoCo fuses the base and what
    is fixed to it into the world); it holds its pose: the gravity torque of each joint at the zero pose within its effort."""
    urdf = Path(urdf)
    checks = []
    add = lambda c, ok, d: checks.append({"check": c, "ok": bool(ok), "detail": d})  # noqa: E731
    root = ET.parse(urdf).getroot()
    r = urdf_robot(urdf)
    add("moving joints", r["joints"], ", ".join(n for n, _, _ in r["joints"]) or "none")
    missing = [m.get("filename") for m in root.iter("mesh") if not (urdf.parent / m.get("filename", "")).is_file()]
    add("mesh files", not missing, "all there" if not missing else f"missing: {', '.join(missing[:3])}")
    bad_mass, bad_I = [], []
    for ln in root.findall("link"):
        m, i = ln.find("inertial/mass"), ln.find("inertial/inertia")
        if m is None:
            continue
        if not float(m.get("value", 0)) > 0:
            bad_mass.append(ln.get("name"))
        if i is not None:
            a = {k: float(i.get(k, 0)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
            e = np.linalg.eigvalsh(np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]]))
            if not (e[0] > 0 and e[0] + e[1] >= e[2] * (1 - 1e-6)):
                bad_I.append(ln.get("name"))
    add("link masses", not bad_mass, "all above 0" if not bad_mass else f"not above 0: {', '.join(bad_mass[:4])}")
    add("inertias", not bad_I, "positive, triangle inequality holds" if not bad_I else f"not physical: {', '.join(bad_I[:4])}")
    bad_lim = [j.get("name") for j in root.findall("joint") if j.get("type") in ("revolute", "prismatic") and j.find("limit") is not None
               and not float(j.find("limit").get("lower", 0)) < float(j.find("limit").get("upper", 0))]
    add("joint limits", not bad_lim, "lower below upper" if not bad_lim else f"not in order: {', '.join(bad_lim)}")
    try:
        import pinocchio as pin

        pm = pin.buildModelFromUrdf(str(urdf))
        add("loads as a robot", True, f"Pinocchio: {pm.nq} joint values")
    except ImportError:
        add("loads as a robot", True, "Pinocchio not installed: not checked")
    except Exception as e:  # noqa: BLE001
        add("loads as a robot", False, f"Pinocchio: {e}")
    mass = None
    try:
        import mujoco

        m = mujoco.MjModel.from_xml_path(str(urdf))
        mass = round(float(m.body_mass.sum()), 4)
        world = _world_links(root)
        moving = sum(float(ln.find("inertial/mass").get("value")) for ln in root.findall("link")
                     if ln.get("name") not in world and ln.find("inertial/mass") is not None)
        add("MuJoCo compiles it", True, f"{m.nbody - 1} bodies, {m.njnt} joints; compiled mass {mass} kg (the base, fixed to the world, left out)")
        add("compiled mass = the URDF's", abs(mass - moving) <= max(1e-3, 0.01 * moving), f"{mass} kg compiled, {moving:.4f} kg in the URDF's moving links")
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        eff = {n: e for n, _, e in r["joints"]}
        worst, who = 0.0, ""
        for jid in range(m.njnt):
            name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, jid)
            if name not in eff or not eff[name] > 0:
                continue
            tau = abs(float(d.qfrc_bias[m.jnt_dofadr[jid]]))
            if tau / eff[name] > worst:
                worst, who = tau / eff[name], f"{name}: {tau:.2f} of {eff[name]:g}"
        add("holds its pose", worst <= 1.0, f"gravity at the zero pose: worst {worst * 100:.0f} % of a joint's effort ({who})")
    except ImportError:
        add("MuJoCo compiles it", True, "MuJoCo not installed: not checked")
    except Exception as e:  # noqa: BLE001
        add("MuJoCo compiles it", False, f"{type(e).__name__}: {str(e).splitlines()[0][:300]}")
    return {"checks": checks, "ok": all(c["ok"] for c in checks), "compiled_mass_kg": mass}


# ---------------------------------------------------------------- the robot folder
def config_text(name: str, urdf: str, joints: list, tip: str, runner: str = "none") -> str:
    """A robotnode config (robot-studio's): the joints, the tip, implicit drives (the full effort at about 6° or 2 mm off)."""
    import yaml

    kinds = [k for _, k, _ in joints]
    effort = [e for _, _, e in joints]
    kp = [round(e / FULL_EFFORT_AT.get(k, FULL_EFFORT_AT["revolute"]), 4) for e, k in zip(effort, kinds)]
    kd = [round(x * DAMPING_RATIO, 5) for x in kp]
    cfg = {"robot": {"name": name, "urdf": urdf, "joints": [n for n, _, _ in joints], "tip": tip, "initial": [0.0] * len(joints)},
           "link": {k: f"{name}_{k}" for k in ("state", "command", "status", "target", "joint_target")},
           "runner": {"kind": runner, "dt": 0.002, "speed": 1.0, "publish_every": 2,
                      "actuator": {"kind": "implicit", "kp": kp, "kd": kd, "effort_limit": [float(e) for e in effort]},
                      "command_timeout": 0.2, "collision": {"simulator": False, "check": "none", "margin": 0.001, "on_hit": "hold"}},
           "controller": {"kind": "task", "path": "joint", "rate": 250, "kp": list(kp), "kd": list(kd)}}
    return (f"# {name}: made from a STEP by model-crafter\n"
            "# runner.kind: none (no simulator) | mujoco | steel | isaac. Collisions between links are off (the parts touch as built at the joints).\n"
            + yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, width=120))


def install(out: Path, urdf: Path, name: str, runner: str = "none") -> dict:
    """The URDF and the files beside it into <out>/robot/ (replacing an earlier export's), its config and <out>/project.yaml."""
    robot = out / "robot"
    if robot.exists():
        shutil.rmtree(robot)
    shutil.copytree(urdf.parent, robot)
    target = robot / f"{name}.urdf"
    if (robot / urdf.name) != target:
        (robot / urdf.name).replace(target)
    r = urdf_robot(target)
    cfg = robot / f"{name}.yaml"
    cfg.write_text(config_text(name, target.name, r["joints"], r["tip"], runner))
    (out / "project.yaml").write_text(f"""# {name}: made from a STEP by model-crafter (its links, joints and masses: robot.json). Open it in robot-studio:
#   python -m worldstudio {out}
# runner.kind in robot/{name}.yaml: none (no simulator) | mujoco | steel | isaac.
project:
  name: {name} (from STEP)
  description: the robot made from its STEP by model-crafter

robots:
  - robot/{name}.yaml
""")
    return {"config": str(cfg), "project": str(out / "project.yaml"), "urdf": str(target), "joints": [n for n, _, _ in r["joints"]], "tip": r["tip"]}


def export(model, engine: str = "auto", runner: str = "none", chord: float = 0.1, collision: str = "parts", log=print) -> dict:
    from model_crafter import solidcraft

    spec = model.spec
    check_spec(spec)
    eng = engine_for(engine)
    t0 = time.time()
    work = model.out / "build" / eng
    log(f"building with {'SolidCraft' if eng == 'solidcraft' else 'the own engine'}")
    built = solidcraft.build(model, spec, work, chord, log) if eng == "solidcraft" else own_build(model, spec, work, collision)
    log("validating")
    val = validate(Path(built["urdf"]))
    inst = install(model.out, Path(built["urdf"]), _name(spec["name"]), runner)
    root = ET.parse(inst["urdf"]).getroot()
    return {"engine": eng, "seconds": round(time.time() - t0, 1), "validation": val, "warnings": built.get("warnings", []),
            "urdf_links": len(root.findall("link")), "urdf_joints": len(root.findall("joint")),
            "mass_kg": round(sum(float(m.get("value")) for m in root.iter("mass")), 4),
            "matched": built.get("matched"), "parts": built.get("parts"), **inst}
