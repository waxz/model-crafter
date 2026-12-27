"""The joints' motors from robot-studio's actuator library (robotnode/actuator_library.yaml: datasheet numbers, each with its source).

    catalog() -> [{id, name, ratio, peak_torque, rated_torque, mass, rotor_inertia, armature, ...}]
    preset(id) -> the joint values the library derives (armature = rotor inertia x ratio², friction, damping, peak / rated torque, mass)
    suggest(model, spec, axes) -> {joint: {motor id, parts}}: the motor part on each joint's bore, matched to the library by its name

A joint's motor in the spec: joint["motor"] = library id. It gives the joint its torque limit (the peak torque), its speed (the
rated speed), the motor parts on its bore their mass (the library's: a vendor's STEP models a motor as its outer solid), and the
drive file its armature, friction and damping. The library is robot-studio's: found by $ROBOTNODE_LIBRARY (its .py), or beside
the studio examples ($STUDIO_EXAMPLES/../robotnode/src/robotnode/actuator_library.py). No library: no motors (said so).
"""

from __future__ import annotations

import importlib.util
import math
import os
import re
from pathlib import Path

_LIB = None


def library():
    """robotnode's actuator_library module (loaded from its file: model-crafter does not need robotnode installed), or None."""
    global _LIB
    if _LIB is not None:
        return _LIB or None
    cands = []
    if os.environ.get("ROBOTNODE_LIBRARY"):
        cands.append(Path(os.environ["ROBOTNODE_LIBRARY"]).expanduser())
    ex = os.environ.get("STUDIO_EXAMPLES")
    if ex:
        cands.append(Path(ex).expanduser().parent / "robotnode" / "src" / "robotnode" / "actuator_library.py")
    cands.append(Path.home() / "dev" / "robot_world" / "robot_studio-commands" / "robotnode" / "src" / "robotnode" / "actuator_library.py")
    for c in cands:
        if c.is_file():
            spec = importlib.util.spec_from_file_location("mc_actuator_library", c)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            _LIB = mod
            return mod
    _LIB = False
    return None


def _key(s: str) -> str:
    return re.sub(r"[^a-z0-9]", "", (s or "").lower())


def catalog() -> list:
    lib = library()
    if lib is None:
        return []
    out = []
    for mid, m in lib.motors().items():
        out.append({"id": mid, "name": m.get("name", mid), "kind": m.get("kind"), "ratio": m.get("ratio"), "peak_torque": m.get("peak_torque"),
                    "rated_torque": m.get("rated_torque"), "mass": m.get("mass"), "rotor_inertia": m.get("rotor_inertia"),
                    "rated_speed": m.get("rated_speed"), "confidence": m.get("confidence"), "source": m.get("source")})
    return out


def preset(mid: str) -> dict | None:
    lib = library()
    if lib is None or not mid:
        return None
    try:
        return lib.preset(mid)
    except (KeyError, ValueError):
        return None


def match(part_name: str) -> str | None:
    """The library motor a part's name names (DM-J4340P -> damiao_dm_j4340p_2ec_24v): the longest library name containing it, the
    24 V one first when there are several."""
    k = _key(part_name)
    if len(k) < 4:
        return None
    hits = [(c["id"], _key(c["name"])) for c in catalog()]
    hits = [h for h in hits if k in h[1] and re.search(r"\d", k)]
    exact = [h for h in hits if re.search(k + r"(2ec|v\d|$)", h[1])]
    hits = exact or hits
    if not hits:
        return None
    hits.sort(key=lambda h: (("48v" in h[0]), len(h[1])))
    return hits[0][0]


def suggest(model, spec: dict, axes: list) -> dict:
    """{joint name: {"motor": library id or None, "parts": [motor part ids on its bore], "name": the part's name}}."""
    from model_crafter.review import on_bore

    out = {}
    named = {}   # (a part is a motor when its name names a library motor, or the scan calls it one)
    for p in model.parts:
        mid = match(p["name"])
        if mid or p.get("kind") == "motors":
            named[p["id"]] = (p, mid)
    for L in spec["links"]:
        J = L.get("joint")
        if not L.get("parent") or not J or J.get("type") == "fixed":
            continue
        on = [a for a in axes if on_bore(a, J["axis"], J["origin_mm"])]
        ids = sorted({i for a in on for i in a["parts"] if i in named})
        mine = {i for x in spec["links"] if x["name"] in (L["name"], L.get("parent")) for i in x["parts"]}
        ids = [i for i in ids if i in mine] or ids   # (the motor of this joint: in its link or its parent)
        out[J["name"]] = {"motor": named[ids[0]][1] if ids else None, "parts": ids, "name": named[ids[0]][0]["name"] if ids else None}
    return out


def apply(spec: dict, model, joint: str, mid: str | None, axes: list) -> dict:
    """The joint's motor set (None: taken away): its torque limit and speed from the library, the motor parts on its bore their mass."""
    L = next((x for x in spec["links"] if x.get("joint") and x["joint"].get("name") == joint), None)
    if L is None:
        raise ValueError(f"no joint {joint}")
    J = L["joint"]
    if not mid:
        J.pop("motor", None)
        return spec
    p = preset(mid)
    if p is None:
        raise ValueError(f"no motor {mid} in the actuator library")
    J["motor"] = mid
    if p.get("peak_torque"):
        J["effort"] = round(float(p["peak_torque"]), 4)
    m = library().motors()[mid]
    if m.get("rated_speed"):
        J["velocity"] = round(float(m["rated_speed"]) * 2 * math.pi / 60, 4)   # rpm at the output -> rad/s
    sug = suggest(model, spec, axes).get(joint) or {}
    pm = spec.setdefault("part_mass", {})
    if p.get("mass"):
        for i in sug.get("parts") or []:
            pm[str(i)] = {"kg": float(p["mass"])}
    return spec


def drive_values(spec: dict, joints: list) -> dict:
    """{armature, friction, damping}: a list each in the joints' order, from each joint's motor (0 without one), and the notes."""
    by = {L["joint"]["name"]: L["joint"] for L in spec["links"] if L.get("joint")}
    out = {"armature": [], "friction": [], "damping": [], "notes": []}
    for n in joints:
        p = preset((by.get(n) or {}).get("motor"))
        for k in ("armature", "friction", "damping"):
            out[k].append(float(p[k]) if p else 0.0)
        if p:
            est = [e for e in p.get("estimated") or [] if e in ("friction", "damping", "armature")]
            out["notes"].append(f"{n}: {p['name']} (armature {p['armature']:.4g} kg m² = rotor {p['rotor_inertia']} x {p['ratio']:g}²"
                                f"{'; ' + ', '.join(est) + ' estimated' if est else ''})")
    return out
