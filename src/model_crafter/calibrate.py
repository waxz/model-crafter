"""A link's correction: what its parts' weighing misses of the link's true (measured, or the reference's) mass, centre and inertia.

A STEP does not hold everything a link weighs (cables, connectors, grease, a print's real fill), and a vendor's inertias are often
made another way. An inertial taken as given is exact but dead: another motor, or a part taken out, does not change it. So the
difference is kept instead (spec link "correction"), and added to what the parts weigh:

    correction = given - weighed        (at the time it is made: calibrate)
    the link   = weighed + correction   (at every build: add)

With the parts as they were, the link is the given one, to rounding; a motor swapped later changes it by that motor's difference.
Mass, first moment and inertia about a point fixed in the CAD are plain sums, so they add and subtract. The correction is not a body:
its mass may be negative (the parts weigh more than the link does). A typed link mass (mass_kg) or a given inertial goes before it.
"""

from __future__ import annotations

import numpy as np


def _about(m: float, c, I, p) -> np.ndarray:
    """An inertia about the com, moved to the point p."""
    d = np.asarray(c, float) - p
    return np.asarray(I, float) + m * ((d @ d) * np.eye(3) - np.outer(d, d))


def clean(d):
    """{mass kg, moment [3] kg m about `at`, I [[3x3]] kg m² about `at`, at [3] m (CAD, as built), from}, or None."""
    try:
        out = {"mass": float(d["mass"]), "moment": [float(x) for x in d["moment"]], "I": [[float(x) for x in r] for r in d["I"]], "at": [float(x) for x in d["at"]]}
    except (KeyError, TypeError, ValueError):
        return None
    if len(out["moment"]) != 3 or len(out["at"]) != 3 or np.shape(out["I"]) != (3, 3) or not np.isfinite(np.r_[out["mass"], out["moment"], np.ravel(out["I"]), out["at"]]).all():
        return None
    return {**out, "from": str(d.get("from") or "")[:200]}


def make(given: tuple, weighed: tuple, src: str) -> dict:
    """The correction from (mass, com m, I about the com) weighed to the one given."""
    (m, c, I), (mw, cw, Iw) = given, weighed
    at = np.round(np.asarray(c, float), 6)
    f = lambda v: float(f"{v:.12g}")   # noqa: E731
    return {"mass": f(m - mw), "moment": [f(x) for x in m * (np.asarray(c) - at) - mw * (np.asarray(cw) - at)],
            "I": [[f(x) for x in r] for r in _about(m, c, I, at) - _about(mw, cw, Iw, at)], "at": [float(x) for x in at], "from": src}


def add(L: dict, mass: float, com, I) -> tuple:
    """(mass, com, I about the com) of a link: its parts' with its correction (none, or a typed mass: as they are)."""
    k = L.get("correction")
    if not k or L.get("mass_kg"):
        return mass, com, I
    at = np.asarray(k["at"], float)
    m = mass + float(k["mass"])
    if m <= 0:
        raise ValueError(f"{L['name']}: its parts weigh {mass:.3f} kg and its correction takes {-k['mass']:.3f} kg off: clear it (Link → Mass), or make it again")
    c = at + (mass * (np.asarray(com, float) - at) + np.asarray(k["moment"], float)) / m
    J = _about(mass, com, I, at) + np.asarray(k["I"], float)
    d = c - at
    J = J - m * ((d @ d) * np.eye(3) - np.outer(d, d))
    return m, c, (J + J.T) / 2


def turned(k: dict, M) -> dict:
    """A correction carried by the rigid move M (4x4, mm: an assembly edit's): it goes with the link it belongs to."""
    M = np.asarray(M, float)
    R, t = M[:3, :3], M[:3, 3] * 1e-3
    return {**k, "at": [float(x) for x in R @ np.asarray(k["at"], float) + t], "moment": [float(x) for x in R @ np.asarray(k["moment"], float)],
            "I": [[float(x) for x in r] for r in R @ np.asarray(k["I"], float) @ R.T]}


def weigh(model, L: dict, spec: dict) -> tuple:
    """(mass, com, I) of a link from its parts alone (materials, fills, own masses)."""
    from model_crafter import urdf_builder as ub
    from model_crafter.model import part_mass_model

    z, ids = model.meshes(), [int(i) for i in L["parts"]]
    ex = model.exact_mass() if hasattr(model, "exact_mass") else {}
    dens, kgs = part_mass_model(spec)(L, ids)
    m, c, I, *_ = ub.inertial([(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in ids], dens, None, [ex.get(i) for i in ids] if ex else None, kgs)
    return m, c, I


def calibrate(model, spec: dict) -> list[dict]:
    """Every given inertial (the reference's) made a correction on what the parts weigh; the links' typed masses cleared (the correction
    holds them). -> [{link, parts_kg, correction_kg, total_kg}]"""
    rows = []
    for L in spec["links"]:
        g = L.get("inertial")
        if not g or not L["parts"]:
            continue
        w = weigh(model, L, spec)
        L["correction"] = make((float(g["mass"]), np.asarray(g["com_mm"], float) * 1e-3, np.asarray(g["I"], float)), w, g.get("from") or "typed")
        L["inertial"], L["mass_kg"] = None, None
        rows.append({"link": L["name"], "parts_kg": round(w[0], 4), "correction_kg": round(L["correction"]["mass"], 4), "total_kg": round(float(g["mass"]), 4)})
    return rows
