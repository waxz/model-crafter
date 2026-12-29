"""Create and validate the URDF, then write a robot folder (a robot-studio project).

    export(model, engine, runner, chord, collision, log)   engine: "auto" (the own), "solidcraft" or "own" -> {engine, urdf, validation, ...}
    own engine: urdf_builder: exact masses and inertias from the STEP's solids (model.exact_mass, OpenCascade; the meshes' only for a
                part with no solid found), a material's density or a typed mass, one URDF link a robot link, collision hulls
    SolidCraft: solidcraft.build: exact solids, one URDF link a part placement fixed to its robot link
    validate(urdf)                                         the checks below -> {checks: [{check, ok, detail}], ok, compiled_mass_kg}

The robot folder: <out>/robot/<name>.urdf (+ meshes), <name>.yaml (a robotnode config: joints, tip, drives from the efforts,
runner.kind), <out>/project.yaml. robot-studio opens it (python -m worldstudio <out>) and moves it in MuJoCo, Steel or Isaac Sim.
"""
from __future__ import annotations

import copy
import json
import math
import os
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

    if choice == "auto":   # (the own engine: exact masses from the STEP's solids too, a URDF link a robot link, seconds not a minute)
        return "own"
    if choice == "solidcraft" and not solidcraft.cli():
        raise RuntimeError("SolidCraft's command line is not installed (python tools/get_solidcraft.py --cli): choose the own engine")
    if choice not in ("solidcraft", "own"):
        raise ValueError("engine: auto | solidcraft | own")
    return choice


def own_build(model, spec: dict, work: Path, collision: str = "parts", colors: bool = True) -> dict:
    from model_crafter import urdf_builder as ub
    from model_crafter.model import materials, part_colors

    pc = part_colors(model, spec) if colors else None   # (before the names are cleaned: the parts' ids are what count)
    spec = {**spec, "name": _name(spec.get("name")),
            "links": [{**L, "name": ub._name(L["name"]), "parent": ub._name(L["parent"]) if L.get("parent") else None} for L in spec["links"]]}
    if (spec.get("build") or {}).get("inertia") == "parts":   # (the builder's own weighing, in place of the inertials given)
        spec["links"] = [{**L, "inertial": None} for L in spec["links"]]
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    exact = model.exact_mass() if hasattr(model, "exact_mass") else {}   # (the STEP's solids: exact masses and inertias)
    from model_crafter.model import part_mass_model

    res = ub.build(spec, model.meshes(), model.parts, work, {k: {"rho": v} for k, v in materials().items()}, collision=collision, colors=pc,
                   exact=exact or None, part_mass=part_mass_model(spec))
    used = sorted({h for r in res.get("links") or [] for h in r.get("visual_colors") or []})
    return {"urdf": res["urdf"], "warnings": res.get("warnings", []), "links": res.get("links"), "colors": used, "weighed": res.get("weighed"), "corrected": res.get("corrected"),
            "masses": "exact (the STEP's solids)" if exact else "from the meshes"}


# ---------------------------------------------------------------- the checks
def urdf_robot(urdf: Path) -> dict:
    """{joints: the moving ones [(name, type, effort)], tip: the end of the longest chain, mimic: those that follow another, up: {link:
    the joint it hangs on, its parent}}."""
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
    return {"joints": moving, "tip": max(depth, key=lambda n: depth[n]) if depth else "",
            "mimic": [j.get("name") for j in root.findall("joint") if j.find("mimic") is not None],
            "up": {j.find("child").get("link"): (j.get("name"), j.find("parent").get("link")) for j in root.findall("joint")}}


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
# ---------------------------------------------------------------- the robotnode config: simulator, actuator, controller
SIMULATORS = ("none", "mujoco", "steel", "isaac")
ACTUATORS = {   # the page's choice -> robotnode.actuator kind, and which simulators take it
    "position": ("implicit", SIMULATORS),                     # the simulator's own joint drive (PD inside the solver): stiff, stable
    "pd_dc_motor": ("pd_dc_motor", SIMULATORS),               # explicit PD on a DC motor's torque-speed line (Isaac Lab's DCMotor)
    "mit": ("mit", ("none", "mujoco", "steel")),              # an MIT-mode drive: q*, dq*, kp, kd, tau_ff each cycle, quantised, delayed
}
CONTROLS = ("position", "mit")   # position: the drive's own gains, a position setpoint; mit: gains and feed-forward torque each cycle
MIT_RANGES = {"p": 12.5, "kp": 500.0, "kd": 5.0}   # the common MIT frame's ranges (Damiao, CubeMars...): p rad, kp, kd
EXPLICIT_DT = 0.001   # s: an explicit drive's step (its PD is computed once a step)


def joint_inertia(urdf: Path) -> dict:
    """{joint: the inertia (kg m2, or kg) it moves at the as-built pose}: the joint-space mass matrix's diagonal (Pinocchio, CRBA)."""
    try:
        import pinocchio as pin

        m = pin.buildModelFromUrdf(str(urdf))
        d = m.createData()
        M = pin.crba(m, d, pin.neutral(m))
        out = {}
        for jid in range(1, m.njoints):
            j = m.joints[jid]
            if j.nv == 1:
                out[m.names[jid]] = float(M[j.idx_v, j.idx_v])
        return out
    except Exception:  # noqa: BLE001  (no Pinocchio: the gains are not capped)
        return {}


STABLE_RATIO = (0.5, 0.2)   # robotnode.actuator's STABLE_RATIO: kd dt / J at most, without and with a torque delay (an explicit drive)


def drive_gains(joints: list, inertia: dict, actuator: str, dt: float) -> tuple[list, list, list[str]]:
    """kp, kd for each joint: the full effort at about 6 degrees (2 mm) off, damped (kd = 0.06 kp). For an explicit drive (its PD
    computed once a step) robotnode's own rule (actuator.suggest_gains): kd <= ratio x J / dt (0.2 with a delay: the MIT drive's
    bus delay; 0.5 without) and inside an MIT frame's range, then kp <= kd^2 / (4 J) (critically damped with that kd), J the inertia
    the joint moves as built. -> (kp, kd, notes on what was lowered)."""
    kp, kd, notes = [], [], []
    ratio = STABLE_RATIO[1 if actuator == "mit" else 0]
    for name, kind, effort in joints:
        p0 = effort / FULL_EFFORT_AT.get(kind, FULL_EFFORT_AT["revolute"])
        p, d = p0, p0 * DAMPING_RATIO
        J = inertia.get(name)
        if actuator == "mit":
            p = min(p, MIT_RANGES["kp"])
        why = ""
        if actuator != "position" and J:
            want = max(d, 2.0 * math.sqrt(p * J))   # (critical damping when the step allows it)
            d = min(want, ratio * J / dt)
            why = f"the {dt * 1e3:g} ms step" if d < want else ""
            if actuator == "mit" and d > MIT_RANGES["kd"]:
                d, why = MIT_RANGES["kd"], f"the MIT frame's kd range ({MIT_RANGES['kd']:g})"
            p = min(p, d * d / (4.0 * J))
        elif actuator == "mit":
            d = min(d, MIT_RANGES["kd"])
        if p < p0 * 0.999:
            notes.append(f"{name}: kp {p0:.4g} -> {p:.4g} with kd {d:.4g}, held by {why or 'the step'} (J {J:.3g} kg m2: critically damped)")
        kp.append(round(p, 4))
        kd.append(round(d, 5))
    return kp, kd, notes


def actuator_text(name: str, joints: list, velocity: dict, kp: list, kd: list, actuator: str, control: str, notes: list, motor: dict | None = None) -> str:
    """robotnode's actuator file (runner.actuator) for the chosen drive."""
    import yaml

    kind = ACTUATORS[actuator][0]
    effort = [float(e) for _, _, e in joints]
    a = {"name": f"{name} ({kind}, made by model-crafter)", "kind": kind, "command": "mit" if control == "mit" else "pd",
         "kp": kp, "kd": kd, "effort_limit": effort}
    if kind == "pd_dc_motor":
        a.update(saturation=effort, velocity_limit=[round(1.5 * velocity.get(n, 3.0), 4) for n, _, _ in joints], delay_steps=0)
    if kind == "mit":
        a.update(mit_ranges={"p": MIT_RANGES["p"], "v": [round(max(1.5 * velocity.get(n, 3.0), 1.0), 3) for n, _, _ in joints],
                             "kp": MIT_RANGES["kp"], "kd": MIT_RANGES["kd"], "t": [round(1.2 * e, 3) for e in effort]},
                 mit_bits={"p": 16, "v": 12, "kp": 12, "kd": 12, "t": 12}, cmd_delay_steps=2, loop_steps=1, current_tau=0.002)
    has = bool(motor and any(motor["armature"]))
    if has:   # (the joints' motors, robotnode's actuator library: armature = rotor inertia x ratio², friction, damping)
        a.update(armature=[round(x, 6) for x in motor["armature"]], damping=[round(x, 6) for x in motor["damping"]], friction=[round(x, 6) for x in motor["friction"]])
    else:
        a.update(armature=0.0, damping=0.0, friction=0.0)
    head = {"implicit": "the simulator's own joint drive (PD inside the solver)",
            "pd_dc_motor": "an explicit PD on a DC motor's torque-speed line (stall = the effort limit, no-load speed 1.5 x the URDF's velocity)",
            "mit": "an MIT-mode drive: q*, dq*, kp, kd and a feed-forward torque each cycle, on the common frame's ranges and bit widths, "
                   "2 steps of bus delay, a 2 ms current loop (typical values, not a datasheet's)"}[kind]
    txt = (f"# {name}'s drives, made by model-crafter: {head}.\n"
           "# effort_limit: the URDF's <limit effort>; kp gives the full effort at about 6 degrees off, kd = 0.06 kp"
           + (", both capped for the explicit drive's step by the inertia each joint moves (Pinocchio, as built)" if kind != "implicit" else "") + ".\n"
           + ("# armature, damping, friction: from each joint's motor (robotnode's actuator library):\n" + "".join(f"#   {n}\n" for n in motor["notes"])
              if has else "# armature, damping, friction: 0 (no motor set on the joints). Set the joints' motors (Joint → Motor) for their own.\n"))
    txt += "".join(f"#   {n}\n" for n in notes)
    return txt + yaml.safe_dump(a, sort_keys=False, default_flow_style=None, width=140)


def config_text(name: str, urdf: str, joints: list, tip: str, runner: str = "none", actuator_file: str | None = None,
                kp: list | None = None, kd: list | None = None, actuator: str = "position", control: str = "position") -> str:
    """A robotnode config (robot-studio's): the joints, the tip, the simulator (runner.kind), the drives (an actuator file, or
    implicit drives inline) and the task controller: position (its gains sent) or MIT (the drive's gains and the feed-forward torque)."""
    import yaml

    kinds = [k for _, k, _ in joints]
    effort = [e for _, _, e in joints]
    if kp is None:
        kp = [round(e / FULL_EFFORT_AT.get(k, FULL_EFFORT_AT["revolute"]), 4) for e, k in zip(effort, kinds)]
        kd = [round(x * DAMPING_RATIO, 5) for x in kp]
    explicit = actuator != "position"
    act = actuator_file or {"kind": "implicit", "kp": kp, "kd": kd, "effort_limit": [float(e) for e in effort]}
    ctrl = {"kind": "task", "path": "joint", "rate": 250}
    if control == "position":
        ctrl.update(kp=list(kp), kd=list(kd))
    ctrl.update(feedforward=True, max_speed=1.0, max_acc=3.0, max_jerk=30.0, max_lin_speed=0.15, max_lin_acc=0.6, max_lin_jerk=3.0,
                max_ang_speed=1.0, max_ang_acc=3.0, max_ang_jerk=15.0)
    cfg = {"robot": {"name": name, "urdf": urdf, "joints": [n for n, _, _ in joints], "tip": tip, "initial": [0.0] * len(joints)},
           "link": {k: f"{name}_{k}" for k in ("state", "command", "status", "target", "joint_target")},
           "runner": {"kind": runner, "dt": EXPLICIT_DT if explicit else 0.002, "speed": 1.0, "publish_every": 4 if explicit else 2,
                      "actuator": act, "command_timeout": 0.2, "collision": {"simulator": False, "check": "none", "margin": 0.001, "on_hit": "hold"}},
           "controller": ctrl}
    ctl_note = ("the task controller sends a position setpoint and its gains (the drive's PD)" if control == "position" else
                "the task controller sends q*, dq* and the feed-forward torque (gravity, inertia) each cycle; the gains are the drive's (actuator file)")
    return (f"# {name}: made from a STEP by model-crafter\n"
            f"# simulator (runner.kind): {runner} (none | mujoco | steel | isaac); drives: {ACTUATORS[actuator][0]}; control: {control}: {ctl_note}.\n"
            "# Collisions between links are off (the parts touch as built at the joints).\n"
            + yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, width=120))


def check_drive(runner: str, actuator: str, control: str) -> None:
    if runner not in SIMULATORS:
        raise ValueError(f"simulator: {', '.join(SIMULATORS)}")
    if actuator not in ACTUATORS:
        raise ValueError(f"actuator: {', '.join(ACTUATORS)}")
    if control not in CONTROLS:
        raise ValueError(f"control: {', '.join(CONTROLS)}")
    if runner not in ACTUATORS[actuator][1]:
        raise ValueError(f"{runner} does not take {ACTUATORS[actuator][0]} drives (it takes: "
                         f"{', '.join(k for k, (_, sims) in ACTUATORS.items() if runner in sims)})")


ROBOT_MARK = ".model-crafter"   # in a robot/ folder model-crafter wrote


def check_folder(out: Path) -> None:
    """ValueError when <out>/robot or <out>/project.yaml is there and was not written by model-crafter: an export would replace it."""
    robot, project = out / "robot", out / "project.yaml"
    mine = project.is_file() and "by model-crafter" in project.read_text(encoding="utf-8", errors="replace")[:2000]
    if robot.exists() and not (robot.is_dir() and (mine or (robot / ROBOT_MARK).is_file() or any(robot.glob("*.model-crafter.json")) or not any(robot.iterdir()))):
        raise ValueError(f"{robot} is there already and was not written by model-crafter: it would be replaced. Move it away, or start with another output folder")
    if project.exists() and not mine:
        raise ValueError(f"{project} is there already and was not written by model-crafter: it would be replaced. Move it away, or start with another output folder")


def _swap_in(src: Path, dst: Path, mark: bool = False) -> None:
    """The folder src copied to dst in dst's place, which goes only once the copy is whole."""
    new, old = dst.with_name(f".{dst.name}.new"), dst.with_name(f".{dst.name}.old")
    for d in (new, old):
        shutil.rmtree(d, ignore_errors=True)
    shutil.copytree(src, new, ignore=shutil.ignore_patterns(ROBOT_MARK))
    if mark:
        (new / ROBOT_MARK).write_text("written by model-crafter: its next export replaces this folder\n", encoding="utf-8")
    if dst.exists():
        dst.replace(old)
    try:
        new.replace(dst)
    except OSError:
        if old.exists():
            old.replace(dst)
        raise
    shutil.rmtree(old, ignore_errors=True)


def _spec_text(model) -> str | None:
    return model.spec_file.read_text(encoding="utf-8") if model.spec_file.is_file() else None


def frozen(model):
    """The model with the robot as it is now: an export works from this, not from what is changed while it runs."""
    m = copy.copy(model)
    m.spec = copy.deepcopy(model.spec)
    m.spec_text = _spec_text(model)
    return m


def install(out: Path, urdf: Path, name: str, runner: str = "none", actuator: str = "position", control: str = "position",
            tip: str | None = None, spec: dict | None = None) -> dict:
    """The URDF and the files beside it into <out>/robot/ (replacing an earlier export's), its config and <out>/project.yaml."""
    check_folder(out)
    robot = out / "robot"
    _swap_in(urdf.parent, robot, mark=True)
    target = robot / f"{name}.urdf"
    if (robot / urdf.name) != target:
        (robot / urdf.name).replace(target)
    check_drive(runner, actuator, control)
    r = urdf_robot(target)
    if tip:
        r["tip"] = tip
    left = []
    if spec and (spec.get("tip") or {}).get("link"):   # (a tip chosen: the controller has the joints down to it; a gripper's fingers past it, no)
        chain, n = set(), r["tip"]
        while n in r["up"] and len(chain) < 1000:
            jn, n = r["up"][n]
            chain.add(jn)
        left = [n for n, _, _ in r["joints"] if n not in chain]
    left += [n for n in r["mimic"] if n not in left]
    r["joints"] = [j for j in r["joints"] if j[0] not in left]
    vel = {j.get("name"): float(j.find("limit").get("velocity", 3.0)) for j in ET.parse(target).getroot().findall("joint") if j.find("limit") is not None}
    from model_crafter import motors

    mv = motors.drive_values(spec, [n for n, _, _ in r["joints"]]) if spec else None
    inertia = joint_inertia(target) if actuator != "position" else {}
    if mv and inertia:   # (the motor's armature adds to what each joint moves: the gains' cap sees both)
        inertia = {n: inertia.get(n, 0.0) + a for (n, _, _), a in zip(r["joints"], mv["armature"])}
    kp, kd, notes = drive_gains(r["joints"], inertia, actuator, EXPLICIT_DT)
    act = robot / f"{name}_actuator.yaml"
    act.write_text(actuator_text(name, r["joints"], vel, kp, kd, actuator, control, notes, mv))
    cfg = robot / f"{name}.yaml"
    cfg.write_text(config_text(name, target.name, r["joints"], r["tip"], runner, act.name, kp, kd, actuator, control))
    (out / "project.yaml").write_text(f"""# {name}: made from a STEP by model-crafter (its links, joints, masses, frames and the builder's options: robot.json, a copy in
# robot/{name}.model-crafter.json). Made again, the same way, without the page:
#   python -m model_crafter build STEP --spec robot/{name}.model-crafter.json --out {out}
# Open it in robot-studio:
#   python -m worldstudio {out}
# runner.kind in robot/{name}.yaml: none (no simulator) | mujoco | steel | isaac.
project:
  name: {name} (from STEP)
  description: the robot made from its STEP by model-crafter

robots:
  - robot/{name}.yaml
""")
    if left:
        notes = [*notes, f"not commanded (past the tip, or following another joint): {', '.join(left)}"]
    return {"config": str(cfg), "project": str(out / "project.yaml"), "urdf": str(target), "joints": [n for n, _, _ in r["joints"]], "tip": r["tip"],
            "drive": {"simulator": runner, "actuator": ACTUATORS[actuator][0], "control": control, "kp": kp, "kd": kd, "notes": notes}}


STUDIO_MARK = ".model-crafter"   # a studio project folder model-crafter wrote (and may write again)


def studio_examples() -> Path | None:
    """robot-studio's examples workspace: $STUDIO_EXAMPLES, else ~/dev/robot_world/robot_studio-commands/examples."""
    for d in (os.environ.get("STUDIO_EXAMPLES"), Path.home() / "dev/robot_world/robot_studio-commands/examples"):
        if d and Path(d).expanduser().is_dir():
            return Path(d).expanduser().resolve()
    return None


def studio_workspaces() -> list[Path]:
    """The studio workspaces on this machine, the default first: studio_examples(), and the examples of a studio beside this repository."""
    dev = Path(__file__).resolve().parents[3]
    out = []
    for d in (studio_examples(), dev / "robot_studio-commands/examples", dev / "world-studio/examples", dev / "robot-studio/examples"):
        if d and d.is_dir() and d.resolve() not in out:
            out.append(d.resolve())
    return out


def studio_workspace(path: str | None) -> Path | None:
    """The workspace of a path as typed (~ and variables allowed), the default one when none is given; None when it is not there."""
    if not (path or "").strip():
        return studio_examples()
    d = Path(os.path.expandvars(path.strip())).expanduser()
    return d.resolve() if d.is_absolute() and d.is_dir() else None


def studio_projects(ws: Path) -> list[dict]:
    """The projects in a workspace: [{name, ours: written by model-crafter (may be written again)}]."""
    return [{"name": f.parent.name, "ours": (f.parent / STUDIO_MARK).is_file()} for f in sorted(ws.glob("*/project.yaml"))]


def studio_folder_state(folder: str, workspace: str | None = None) -> dict:
    """Where a studio export would go and whether it may: {path, exists, ours, ok, why}. workspace: a folder of projects, else the default."""
    ws = studio_workspace(workspace)
    if ws is None and (workspace or "").strip():
        return {"ok": False, "why": f"no such folder: {workspace.strip()} (a full path, or one from ~)"}
    name = re.sub(r"[^\w.-]", "_", (folder or "").strip()).strip("._")
    if ws is None:
        return {"ok": False, "why": "robot-studio's examples folder not found (set STUDIO_EXAMPLES)"}
    if not name:
        return {"ok": False, "why": "a folder name"}
    d = ws / name
    ours = (d / STUDIO_MARK).is_file()
    if d.exists() and not ours:
        return {"ok": False, "path": str(d), "exists": True, "ours": False,
                "why": f"{d.name} is in the examples already and was not written by model-crafter: choose another name"}
    return {"ok": True, "path": str(d), "exists": d.exists(), "ours": ours, "workspace": str(ws)}


def _step_text(step: Path, project: Path | None = None) -> str:
    """The STEP's path as a project file has it: relative to the project when both are in one studio, else from ~ when it is there."""
    step = Path(step).resolve()
    if project is not None and project.parent.parent in step.parents:
        return Path(os.path.relpath(step, project)).as_posix()
    for home in (Path.home(), Path.home().resolve()):
        if home in step.parents:
            return f"~/{step.relative_to(home).as_posix()}"
    return str(step)


def _portable(path: str) -> str:
    """A folder's path from $STUDIO_EXAMPLES or ~ when it is in there."""
    p, ws = Path(os.path.expandvars(path)).expanduser(), studio_examples()
    for top, name in ((ws, "$STUDIO_EXAMPLES"), (Path.home(), "~")):
        if top and p.is_relative_to(top):
            return f"{name}/{p.relative_to(top).as_posix()}".removesuffix("/.")
    return path


def _copy_spec(text: str | None, dst: Path) -> None:
    """robot.json as it goes with the robot: the STEP by its name (the parts are known by their own name, volume and place)."""
    if text is None:
        return
    s = json.loads(text)
    if isinstance(s.get("source"), dict) and s["source"].get("file"):
        s["source"]["file"] = Path(s["source"]["file"]).name
    for of, k in (("build", "workspace"), ("asset", "to")):   # (folders of this machine: as another one may have them)
        if isinstance(s.get(of), dict) and s[of].get(k):
            s[of][k] = _portable(s[of][k])
    dst.write_text(json.dumps(s, indent=1), encoding="utf-8")


def studio_export(model, robot_dir: Path, name: str, folder: str, runner: str = "none", workspace: str | None = None) -> dict:
    """The robot folder (URDF, meshes, robotnode config) and a project.yaml as a project of robot-studio's examples workspace:
    <workspace>/<folder>/{project.yaml, robot/, cad_robot.json, .model-crafter}. A folder model-crafter did not write is never touched;
    in its own, those four are replaced and anything else (a README, notes) is left."""
    st = studio_folder_state(folder, workspace)
    if not st["ok"]:
        raise ValueError(st["why"])
    d = Path(st["path"])
    if (d / "robot").resolve() == Path(robot_dir).resolve():
        raise ValueError(f"{d} is this robot's own folder already: choose another name")
    d.mkdir(parents=True, exist_ok=True)
    _swap_in(robot_dir, d / "robot")
    _copy_spec(model.spec_text if hasattr(model, "spec_text") else _spec_text(model), d / "cad_robot.json")
    step = _step_text(model.step, d)
    (d / "project.yaml").write_text(f"""# {name}: made from its STEP by model-crafter. cad_robot.json (cad.spec) is everything it was made from: the links, joints,
# masses, frames, the reference URDF and the builder's options (engine, detail, collision, simulator, drives); robot/: the URDF and its
# robotnode config. Made again, the same way, without the page:
#   python -m model_crafter build {step} --spec cad_robot.json --out <a folder>
# Written again by model-crafter's Export to Studio: edit the robot there, not here.
# runner.kind in robot/{name}.yaml: none (no simulator) | mujoco | steel | isaac.
project:
  name: {name} (model-crafter)
  description: the robot made from its STEP by model-crafter

cad:                        # its CAD model, and the robot made from it (spec: model-crafter's robot.json)
  file: {step}
  robot: robot/{name}.yaml
  spec: cad_robot.json

robots:                     # robotnode configs, relative to this file
  - robot/{name}.yaml
""")
    (d / STUDIO_MARK).write_text(json.dumps({"step": step, "written": time.strftime("%Y-%m-%d %H:%M:%S"), "robot": name}))
    top = Path(st["workspace"]).parent   # (a studio's own workspace: opened from its folder; another: by its full path)
    rel = os.path.relpath(d, top) if (top / "worldstudio/run.sh").is_file() else str(d)
    return {"path": str(d), "project": str(d / "project.yaml"), "open": f"worldstudio/run.sh studio {rel}", "replaced": st["exists"]}


def export(model, engine: str = "auto", runner: str = "none", chord: float = 0.1, collision: str = "parts", log=print, colors: bool = True,
           studio: str | None = None, actuator: str = "position", control: str = "position", detail: str = "normal",
           reference: str | None = None, workspace: str | None = None) -> dict:
    from model_crafter import solidcraft

    if not hasattr(model, "spec_text"):
        model = frozen(model)
    spec = model.spec
    check_spec(spec)
    check_folder(model.out)   # (before the work, not after it)
    check_drive(runner, actuator, control)
    from model_crafter.frames import DETAIL

    if detail not in DETAIL:
        raise ValueError(f"visual detail: {', '.join(DETAIL)}")
    eng = engine_for(engine)
    t0 = time.time()
    work = model.out / "build" / eng
    log(f"building with {'SolidCraft' if eng == 'solidcraft' else 'the own engine'}")
    built = solidcraft.build(model, spec, work, chord, log) if eng == "solidcraft" else own_build(model, spec, work, collision, colors)
    if eng == "solidcraft" and spec.get("collide"):
        built.setdefault("warnings", []).insert(0, "SolidCraft does not know which parts were chosen to collide: every part does; the own engine does what was chosen")
    if eng == "solidcraft" and spec.get("part_mass"):
        built.setdefault("warnings", []).insert(0, f"SolidCraft takes each link's material only: the {len(spec['part_mass'])} parts' own materials, "
                                                   "fills and masses are not in this URDF (the own engine has them)")
    if eng == "solidcraft" and any(L.get("correction") or L.get("inertial") for L in spec["links"]):
        built.setdefault("warnings", []).insert(0, "SolidCraft weighs the parts itself: the links' given inertials and corrections are not in this URDF (the own engine has them)")
    from model_crafter import frames
    from model_crafter import urdf_builder as ub
    from model_crafter.solidcraft import PREFIX

    names = {L["name"]: (PREFIX + L["name"] if eng == "solidcraft" else ub._name(L["name"])) for L in spec["links"]}
    if eng == "solidcraft":   # (one URDF link a part placement: folded into one a robot link, the collisions their hulls)
        log("one URDF link a robot link")
        built["merged"] = frames.merge_fixed(Path(built["urdf"]), set(names.values()), names[spec["links"][0]["name"]],
                                             "hull" if collision == "hull" else "parts")
    if detail != "full":
        log(f"lighter visuals ({detail})")
        built["visuals"] = frames.simplify_visuals(Path(built["urdf"]), detail)
    log("link frames and the end effector")
    tip = frames.reframe(Path(built["urdf"]), spec, names)
    from model_crafter.reference import ref_path, same_robot

    ref = ref_path(reference)
    log("validating")
    val = validate(Path(built["urdf"]))
    from model_crafter import review

    findings = review.review_urdf(Path(built["urdf"]), spec)
    cmp = None
    if reference and ref is None:   # (the robot's own numbers are in its file: it is built, only not compared)
        findings.append({"level": "warn", "step": "reference", "title": "not compared: the reference URDF is not on this machine", "detail": str(reference), "fix": {"do": "reference"}})
    elif reference:
        log("comparing with the reference")
        try:
            cmp = review.agreement(Path(built["urdf"]), ref)
            findings += cmp["findings"]
            cmp["same"] = same_robot(Path(built["urdf"]), ref)
        except Exception as e:  # noqa: BLE001
            findings.append({"level": "warn", "step": "urdf", "title": "the reference could not be compared", "detail": f"{type(e).__name__}: {e}", "fix": None})
    inst = install(model.out, Path(built["urdf"]), _name(spec["name"]), runner, actuator, control, tip=tip, spec=spec)
    root = ET.parse(inst["urdf"]).getroot()
    # everything it was made from, with the robot: python -m model_crafter build ... --spec it
    _copy_spec(model.spec_text, Path(inst["urdf"]).parent / f"{_name(spec['name'])}.model-crafter.json")
    if studio:
        log("writing the studio project")
        inst["studio"] = studio_export(model, Path(inst["urdf"]).parent, _name(spec["name"]), studio, runner, workspace)
    inst["colors"] = built.get("colors")
    return {"engine": eng, "seconds": round(time.time() - t0, 1), "validation": val, "warnings": built.get("warnings", []),
            "urdf_links": len(root.findall("link")), "urdf_joints": len(root.findall("joint")),
            "mass_kg": round(sum(float(m.get("value")) for m in root.iter("mass")), 4),
            "matched": built.get("matched"), "parts": built.get("parts"), "merged": built.get("merged"), "visuals": built.get("visuals"),
            "weighed": built.get("weighed"), "corrected": built.get("corrected"),
            "review": findings, "compare": cmp, "reference": reference, **inst}
