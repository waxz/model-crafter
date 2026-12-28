"""A light joint simulator for the robot being built: the joints follow their commands, the parts move with their links, and the
load gravity puts on each joint is weighed against its effort. Plain Python and NumPy, a 50 Hz loop: no physics engine (the
heavy simulators, MuJoCo, Steel, Isaac Sim, take the exported URDF in robot-studio).

    sim = JointSim(spec, link_mass, on_poses, on_state)     # link_mass {link: (kg, com m as built)}
    sim.start(); sim.command({"j2": 30.0}); sim.sweep(); sim.home(); sim.stop()

What it does:
  motion    each joint moves to its target on a trapezoid: at most its speed (the joint's velocity, rad/s or m/s), speeding up and
            slowing down at ACCEL_PER_SPEED x that a second; held in its limits (degrees or mm, as the page has them; continuous: none)
  pose      a link's pose (as built: identity) is its parent's times its joint's motion about the joint's axis as built,
            T(child) = T(parent) . M(joint, q): the same chain the URDF will have
  load      the torque (N m) or force (N) each joint needs to hold its links still against gravity (-z), from each link's mass and
            centre of mass: its share of the effort limit; above it, the joint is marked overloaded (it does not sag here)
Not here: dynamics (inertia, the drives' own response), contacts and self-collision.
"""

from __future__ import annotations

import math
import random
import threading
import time

import numpy as np

RATE = 50.0              # loop, Hz
POSE_EVERY = 4           # the parts moved every 4 steps (12.5 Hz: 326 meshes moved cost ~16 ms in viser)
STATE_EVERY = 5          # the page told every 5 steps (10 Hz)
ACCEL_PER_SPEED = 4.0    # a joint reaches its full speed in 1/4 s
G = np.array([0.0, 0.0, -9.81])


def _rot(a: np.ndarray, ang: float) -> np.ndarray:
    a = a / (np.linalg.norm(a) or 1.0)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


class JointSim:
    def __init__(self, spec: dict, link_mass: dict, on_poses=None, on_state=None):
        self.on_poses, self.on_state = on_poses, on_state
        self.lock = threading.RLock()
        self.thread = None
        self.running = False
        self.speed = 1.0
        self.queue: list[dict] = []   # targets one after another (a sweep)
        self.mode = "idle"
        self.rebuild(spec, link_mass)

    # ---------------------------------------------------------------- the robot
    def rebuild(self, spec: dict, link_mass: dict) -> None:
        """The chain from the robot's spec; the joints' positions are kept by name, the loads weighed for them."""
        with self.lock:   # (the loop may be running)
            self._rebuild(spec, link_mass)

    def _rebuild(self, spec: dict, link_mass: dict) -> None:
        old = {j["name"]: (j["q"], j["target"]) for j in getattr(self, "joints", [])}
        links = spec["links"]
        names = {L["name"] for L in links}
        self.parent = {L["name"]: (L.get("parent") if L.get("parent") in names else None) for L in links}
        order, seen = [], set()

        def visit(n, depth=0):
            if n in seen or depth > 64:
                return
            p = self.parent[n]
            if p is not None:
                visit(p, depth + 1)
            seen.add(n)
            order.append(n)

        for L in links:
            visit(L["name"])
        self.order = order
        self.joints, self.jof = [], {}
        for L in links:
            J = L.get("joint")
            if not self.parent[L["name"]] or not J or J.get("type") == "fixed":
                continue
            prism = J.get("type") == "prismatic"
            cont = J.get("type") == "continuous"
            k = 1e-3 if prism else math.pi / 180   # page units (mm, degrees) -> m, rad
            lo, hi = (-math.inf, math.inf) if cont else (float(J.get("lower", -180)) * k, float(J.get("upper", 180)) * k)
            vmax = float(J.get("velocity") or (0.2 if prism else 2.0))
            q0, t0 = old.get(J["name"], (0.0, 0.0))
            j = {"name": J["name"], "link": L["name"], "type": "prismatic" if prism else ("continuous" if cont else "revolute"),
                 "axis": np.asarray(J.get("axis") or [0, 0, 1], float), "point": np.asarray(J.get("origin_mm") or [0, 0, 0], float) * 1e-3,
                 "lo": lo, "hi": hi, "k": k, "vmax": max(vmax, 1e-3), "effort": float(J.get("effort") or 0.0),
                 "q": float(np.clip(q0, lo, hi)), "target": float(np.clip(t0, lo, hi)), "v": 0.0, "load": 0.0}
            j["axis"] = j["axis"] / (np.linalg.norm(j["axis"]) or 1.0)
            self.jof[L["name"]] = j
            self.joints.append(j)
        self.mass = {n: (float(m), np.asarray(c, float)) for n, (m, c) in link_mass.items()}
        self.kids = {n: [c for c, p in self.parent.items() if p == n] for n in self.parent}
        by = {j["name"]: j for j in self.joints}
        for L in links:   # a joint that mimics another (a gripper's second finger): it follows it, it takes no command
            mi, j = (L.get("joint") or {}).get("mimic"), self.jof.get(L["name"])
            if j and mi and by.get(mi.get("joint")) not in (None, j):
                j["mimic"] = (by[mi["joint"]], float(mi.get("multiplier", 1)), float(mi.get("offset") or 0))
        for j in self.joints:   # (one that ends up following itself: free, as the URDF's readers would refuse it)
            n, k = j, 0
            while n.get("mimic") and k <= len(self.joints):
                n, k = n["mimic"][0], k + 1
            if n.get("mimic"):
                j.pop("mimic")
        self.follow()
        self.loads(self.poses())

    def follow(self) -> None:
        """The mimicking joints put where the joint they follow has them, in their limits."""
        def at(j):
            if not j.get("mimic"):
                return j["q"], j["v"]
            lead, k, off = j["mimic"]
            q, v = at(lead)
            return k * q + off, k * v

        for j in self.joints:
            if j.get("mimic"):
                q, v = at(j)
                j["q"], j["v"] = float(np.clip(q, j["lo"], j["hi"])), v
                j["target"] = j["q"]

    def motion(self, j: dict, q: float) -> np.ndarray:
        T = np.eye(4)
        if j["type"] == "prismatic":
            T[:3, 3] = j["axis"] * q
        else:
            R = _rot(j["axis"], q)
            T[:3, :3], T[:3, 3] = R, j["point"] - R @ j["point"]
        return T

    def poses(self) -> dict:
        """{link: 4x4} in the assembly's frame (identity: as built)."""
        T = {}
        for n in self.order:
            p = self.parent[n]
            base = T[p] if p is not None else np.eye(4)
            j = self.jof.get(n)
            T[n] = base @ self.motion(j, j["q"]) if j else base
        return T

    def loads(self, T: dict) -> None:
        """Each joint's holding torque (force) against gravity, from the links it carries."""
        def subtree(n):
            out = [n]
            for c in self.kids.get(n, []):
                out += subtree(c)
            return out

        for j in self.joints:
            P = T[self.parent[j["link"]]] if self.parent[j["link"]] else np.eye(4)
            a = P[:3, :3] @ j["axis"]
            p = P[:3, :3] @ j["point"] + P[:3, 3]
            tau = 0.0
            for n in subtree(j["link"]):
                m, c = self.mass.get(n, (0.0, np.zeros(3)))
                if m <= 0:
                    continue
                cw = T[n][:3, :3] @ c + T[n][:3, 3]
                f = m * G
                tau += float(np.dot(f, a)) if j["type"] == "prismatic" else float(np.dot(np.cross(cw - p, f), a))
            j["load"] = -tau   # what the drive must give

    # ---------------------------------------------------------------- commands (page units: degrees, mm)
    def command(self, targets: dict, clear_queue: bool = True) -> None:
        with self.lock:
            if clear_queue:
                self.queue = []
                self.mode = "command"
            for j in self.joints:
                if j["name"] in targets and targets[j["name"]] is not None and not j.get("mimic"):
                    j["target"] = float(np.clip(float(targets[j["name"]]) * j["k"], j["lo"], j["hi"]))

    def home(self) -> None:
        self.command({j["name"]: 0.0 for j in self.joints})
        self.mode = "home"

    def halt(self) -> None:
        with self.lock:
            self.queue = []
            for j in self.joints:
                j["target"], j["v"] = j["q"], 0.0
            self.mode = "idle"

    def randomise(self, share: float = 0.6) -> None:
        t = {}
        for j in self.joints:
            lo, hi = (j["lo"], j["hi"]) if math.isfinite(j["lo"]) else (-math.pi, math.pi)
            mid, half = (lo + hi) / 2, (hi - lo) / 2 * share
            t[j["name"]] = random.uniform(mid - half, mid + half) / j["k"]
        self.command(t)
        self.mode = "random"

    def sweep(self) -> None:
        """Each joint in turn to its lower limit, its upper limit, and back to 0 (a full turn's joints: ±90°)."""
        steps = []
        for j in self.joints:
            if j.get("mimic"):
                continue
            lo, hi = (j["lo"], j["hi"]) if math.isfinite(j["lo"]) else (-math.pi / 2, math.pi / 2)
            for v in (lo, hi, 0.0):
                steps.append({j["name"]: v / j["k"]})
        self.command({j["name"]: 0.0 for j in self.joints})
        with self.lock:
            self.queue = steps
            self.mode = "sweep"

    # ---------------------------------------------------------------- the loop
    def step(self, dt: float) -> bool:
        moving = False
        with self.lock:
            for j in self.joints:
                if j.get("mimic"):
                    continue
                vmax = j["vmax"] * self.speed
                amax = vmax * ACCEL_PER_SPEED
                e = j["target"] - j["q"]
                if abs(e) < 1e-6 and abs(j["v"]) < 1e-4:
                    j["q"], j["v"] = j["target"], 0.0
                    continue
                want = math.copysign(min(vmax, math.sqrt(2 * amax * abs(e))), e)
                dv = float(np.clip(want - j["v"], -amax * dt, amax * dt))
                j["v"] += dv
                nq = j["q"] + j["v"] * dt
                if (j["target"] - nq) * e <= 0 and abs(j["v"]) <= amax * dt * 2:   # (arrived)
                    nq, j["v"] = j["target"], 0.0
                j["q"] = float(np.clip(nq, j["lo"], j["hi"]))
                if j["q"] in (j["lo"], j["hi"]) and j["q"] != j["target"]:
                    j["v"] = 0.0
                moving = True
            self.follow()
            if not moving and self.queue:
                self.command(self.queue.pop(0), clear_queue=False)
                moving = True
            elif not moving and self.mode in ("sweep", "home", "random", "command"):
                self.mode = "idle"
        return moving

    def state(self) -> dict:
        with self.lock:
            return self._state()

    def _state(self) -> dict:
        out = []
        for j in self.joints:
            k = j["k"]
            eff = j["effort"]
            out.append({"name": j["name"], "link": j["link"], "type": j["type"], "q": round(j["q"] / k, 3), "target": round(j["target"] / k, 3),
                        "v": round(j["v"] / k, 2), "lo": None if not math.isfinite(j["lo"]) else round(j["lo"] / k, 3),
                        "hi": None if not math.isfinite(j["hi"]) else round(j["hi"] / k, 3), "unit": "mm" if j["type"] == "prismatic" else "°",
                        "load": round(j["load"], 4), "effort": eff, "follows": j["mimic"][0]["name"] if j.get("mimic") else None,
                        "load_pct": round(100 * abs(j["load"]) / eff, 1) if eff > 0 else None})
        return {"running": self.running, "mode": self.mode, "speed": self.speed, "queue": len(self.queue), "joints": out,
                "moving": any(abs(j["v"]) > 0 for j in self.joints), "overloaded": [j["name"] for j in self.joints if j["effort"] > 0 and abs(j["load"]) > j["effort"]]}

    def _loop(self) -> None:
        dt, n, was = 1.0 / RATE, 0, True
        T = self.poses()
        self.loads(T)
        if self.on_poses:
            self.on_poses(T, True)
        while self.running:
            t0 = time.time()
            try:
                n, was = self._tick(dt, n, was)
            except Exception as e:  # noqa: BLE001  (a drawing error must not stop the joints)
                print(f"sim: {e}")
            time.sleep(max(0.0, dt - (time.time() - t0)))

    def _tick(self, dt: float, n: int, was: bool):
        moving = self.step(dt)
        n += 1
        if moving or was:
            with self.lock:
                T = self.poses()
                self.loads(T)
            if self.on_poses and (n % POSE_EVERY == 0 or not moving):
                self.on_poses(T, not moving)   # (the axes redrawn once the motion stops)
        if self.on_state and ((moving and n % STATE_EVERY == 0) or (was and not moving)):   # (and once when it stops)
            self.on_state(self.state())
        return n, moving

    def start(self) -> None:
        if self.running:
            return
        self.loads(self.poses())   # (the loads at once: the first answer has them, not only the loop's first step)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.running = False
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        self.thread = None
