"""model-crafter's web page: viser's 3D view and our own HTML panel on one port (viser-webui: viser proxied under /viser/).

The panel (web/panel.html, panel.js, panel.css) owns the editing of the robot (robot.json, sent whole on each change); the server owns
the 3D view (step_parts.PartsView: the parts, the selection, the picks, the arrows, the axes' lines, the explosion) and tells the page
what a click there changed (events "view" and "picked").

    GET  /api/state              the file, the parts, the robot, the materials, the engines, the view
    POST /api/view               {op: select | show | hide | isolate | showall | zoom | see | tint | arrows | clear, ids?, mode?, on?}
    POST /api/axes               {min_d_mm, small} -> the detected axes
    POST /api/axes_show          {lines: [{axis, origin_mm, length_mm, active, label}]}
    POST /api/explode            {by: subs | links, amount, parts}
    POST /api/spec               {spec} -> saved (normalised)
    POST /api/links_from_subs    {skip_small} -> spec
    POST /api/auto_joints        -> spec, said
    POST /api/pick               {link: k | null} -> picking the faces of link k's joint in the 3D view (or stop)
    POST /api/masses             -> each link's mass, centre of mass, inertia (from the meshes)
    POST /api/export             {engine, runner, chord, collision} -> started; event "job" as it goes and when done
"""
from __future__ import annotations

import threading
import time
from pathlib import Path

import numpy as np

from model_crafter import export as ex
from model_crafter import solidcraft
from model_crafter.model import Model, auto_joints, clean_name, links_from_subs, materials, new_joint

WEB = Path(__file__).resolve().parent / "web"
LINK_RGB = [(70, 120, 220), (230, 120, 50), (60, 170, 100), (200, 70, 150), (215, 180, 40), (50, 180, 195), (140, 100, 215), (175, 120, 80),
            (110, 150, 50), (225, 80, 90)]


class _Scene:   # what PartsView needs of a scene: the viser server, and a switch for other objects (none here)
    def __init__(self, server):
        self.server = server

    def set_hidden(self, on: bool) -> None:
        pass


def _view_class():
    from model_crafter.step_parts import PartsView

    class View(PartsView):
        """PartsView telling the page when a click in the 3D view changes the selection or a joint's picked faces."""

        def __init__(self, scene, app):
            super().__init__(scene)
            self.app = app

        def select(self, ids, mode="set"):
            super().select(ids, mode)
            self.app.publish_view()

        def _joint_overlay(self, key):
            super()._joint_overlay(key)
            self.app.faces_picked(key)

    return View


class Crafter:
    def __init__(self, model: Model, host: str = "127.0.0.1", port: int = 8300, allowed_hosts=()):
        from viser_webui import ApiError, WebUI

        self.ApiError = ApiError
        self.model = model
        self.ui = WebUI(title=f"model-crafter · {model.step.name}", panel=WEB / "panel.html", static=WEB, host=host, port=port,
                        panel_width=480, allowed_hosts=list(allowed_hosts) or None)
        self.view = _view_class()(_Scene(self.ui.viser), self)
        self.lock = threading.RLock()
        self.status = "reading the file…"
        self.loaded = False
        self.job = {"state": "idle"}
        self.tint_on = False
        self.arrows = "open"
        self.open_link = 0
        self._routes()
        threading.Thread(target=self._load, daemon=True).start()

    # ---------------------------------------------------------------- loading
    def _say(self, s: str) -> None:
        self.status = s
        self.ui.publish("status", {"text": s, "loaded": self.loaded})

    def _load(self) -> None:
        try:
            self.model.load(log=lambda s: self._say(s[-200:]))
            self.view.load(self.model.cache)
            self.view.show([p["id"] for p in self.model.parts if p["id"] in self.model.meshed], isolate=False, frame=True)
            self.loaded = True
            self._say(f"{len(self.model.parts)} parts")
            self.ui.publish("loaded", {})
        except Exception as e:  # noqa: BLE001
            self._say(f"failed: {e}")

    # ---------------------------------------------------------------- the view
    def view_state(self) -> dict:
        v = self.view
        return {"selected": list(v.selected), "shown": list(v.shown), "mode": v.mode, "see_through": v.see_through}

    def publish_view(self) -> None:
        self.ui.publish("view", self.view_state())

    def faces_picked(self, key: str) -> None:
        inf = self.view.jinfo.get(key)
        k = int(key[3:])
        links = self.model.spec["links"]
        out = {"link": k, "info": inf}
        if inf and inf.get("axis") and k < len(links) and links[k].get("joint"):
            with self.lock:
                J = links[k]["joint"]
                J["axis"] = [float(x) for x in inf["axis"]]
                J["origin_mm"] = [round(float(x) * 1000, 3) for x in inf["axis_centre"]]
                self.model.save_spec()
            out["joint"] = J
            self.draw_arrows()
        self.ui.publish("picked", out)

    def draw_tint(self) -> None:
        tint = {}
        if self.tint_on:
            for k, L in enumerate(self.model.spec["links"]):
                for pid in L["parts"]:
                    tint[pid] = LINK_RGB[k % len(LINK_RGB)]
        self.view.set_tint(tint)

    def draw_arrows(self) -> None:
        items = []
        for k, L in enumerate(self.model.spec["links"]):
            J = L.get("joint")
            if not L.get("parent") or not J or J.get("type") == "fixed":
                continue
            if self.arrows == "all" or (self.arrows == "open" and k == self.open_link):
                items.append({"axis": J["axis"], "origin_mm": J["origin_mm"], "label": J["name"], "active": k == self.open_link})
        self.view.show_axes(items)

    # ---------------------------------------------------------------- the API
    def _need(self):
        if not self.loaded:
            raise self.ApiError("the file is still being read")

    def _routes(self) -> None:
        ui, E = self.ui, self.ApiError

        @ui.get("/api/state")
        def state(q):
            m = self.model
            return {"file": m.step.name, "path": str(m.step), "out": str(m.out), "status": self.status, "loaded": self.loaded,
                    "parts": [{k: p.get(k) for k in ("id", "name", "group", "kind", "vol_cm3", "ext_mm", "bbox_mm", "tris", "faces")} | {"meshed": p["id"] in m.meshed}
                              for p in m.parts] if self.loaded else [],
                    "spec": m.spec, "materials": materials(), "solidcraft": bool(solidcraft.cli()), "job": self.job,
                    "view": self.view_state(), "tint": self.tint_on, "arrows": self.arrows, "open_link": self.open_link}

        @ui.post("/api/view")
        def view(b):
            self._need()
            v, op = self.view, b.get("op")
            ids = [int(i) for i in b.get("ids") or []]
            meshed = self.model.meshed
            if op == "select":
                v.select(ids, b.get("mode") or "set")
            elif op == "clear":
                v.select([], "set")
            elif op == "show":   # exactly these shown
                v.show([i for i in ids if i in meshed], isolate=False, frame=bool(b.get("frame")))
            elif op == "isolate":
                v.show([i for i in ids if i in meshed], isolate=False, frame=True)
            elif op == "hide":
                v.show([i for i in v.shown if i not in ids], isolate=False, frame=False)
            elif op == "add":
                v.show(sorted(set(v.shown) | {i for i in ids if i in meshed}), isolate=False, frame=False)
            elif op == "zoom":
                if ids or v.shown:
                    v.frame(ids or list(v.shown))
            elif op == "see":
                v.set_see_through(bool(b.get("on")))
            elif op == "tint":
                self.tint_on = bool(b.get("on"))
                self.draw_tint()
            elif op == "arrows":
                self.arrows = b.get("mode") if b.get("mode") in ("off", "open", "all") else "open"
                if "open_link" in b:
                    self.open_link = int(b["open_link"])
                self.draw_arrows()
            else:
                raise E(f"view: unknown op {op}")
            return self.view_state()

        @ui.post("/api/axes")
        def axes(b):
            self._need()
            return {"axes": self.model.axes(float(b.get("min_d_mm", 4)), bool(b.get("small")))}

        @ui.post("/api/axes_show")
        def axes_show(b):
            self._need()
            self.view.show_candidates([x for x in b.get("lines") or [] if isinstance(x, dict)][:200])
            return {}

        @ui.post("/api/explode")
        def explode(b):
            self._need()
            by = "links" if b.get("by") == "links" else "subs"
            from model_crafter.model import sub_of

            parents = axes = None
            if by == "links":
                links = self.model.spec["links"]
                groups = {pid: L["name"] for L in links for pid in L["parts"]}
                for p in self.model.parts:
                    groups.setdefault(p["id"], "(none)")
                parents = {L["name"]: L.get("parent") for L in links}
                axes = {L["name"]: (np.asarray(L["joint"]["origin_mm"], float) * 1e-3, np.asarray(L["joint"]["axis"], float))
                        for L in links if L.get("parent") and L.get("joint")}
            else:
                groups = {p["id"]: sub_of(p.get("group", "")) for p in self.model.parts}
            self.view.explode(groups, min(3.0, max(0.0, float(b.get("amount", 0)))), min(3.0, max(0.0, float(b.get("parts", 0)))), parents, axes, {}, by)
            return {}

        @ui.post("/api/spec")
        def spec(b):
            self._need()
            s = b.get("spec")
            if not isinstance(s, dict) or not isinstance(s.get("links"), list) or not s["links"]:
                raise E("spec: {name, links: [...]}")
            valid = {p["id"] for p in self.model.parts}
            links, names = [], set()
            for k, L in enumerate(s["links"]):
                n = clean_name(L.get("name"))
                while n in names:
                    n += "_"
                names.add(n)
                J = L.get("joint") if L.get("parent") else None
                if L.get("parent") and not J:
                    J = new_joint(k)
                links.append({"name": n, "parts": sorted({int(i) for i in L.get("parts") or [] if int(i) in valid}), "material": L.get("material") or "aluminium 6061-T6",
                              "mass_kg": float(L["mass_kg"]) if L.get("mass_kg") else None, "parent": L.get("parent") or None,
                              "joint": ({**new_joint(k), **J, "name": clean_name(J.get("name"), f"j{k}")} if J else None)})
            with self.lock:
                self.model.spec = {"name": clean_name(s.get("name"), "robot"), "origin_mm": list(s.get("origin_mm") or [0, 0, 0]), "links": links}
                self.model.save_spec()
            if "open_link" in b:
                self.open_link = int(b["open_link"])
            self.draw_tint()
            self.draw_arrows()
            return {"spec": self.model.spec}

        @ui.post("/api/links_from_subs")
        def from_subs(b):
            self._need()
            with self.lock:
                self.model.spec["links"] = links_from_subs(self.model, bool(b.get("skip_small", True)))
                self.model.save_spec()
            self.draw_tint()
            self.draw_arrows()
            return {"spec": self.model.spec}

        @ui.post("/api/auto_joints")
        def auto(b):
            self._need()
            with self.lock:
                said = auto_joints(self.model, self.model.axes(float(b.get("min_d_mm", 4)), False))
                self.model.save_spec()
            self.draw_arrows()
            return {"spec": self.model.spec, "said": said}

        @ui.post("/api/pick")
        def pick(b):
            self._need()
            k = b.get("link")
            self.view.set_pick(None if k is None else f"jax{int(k)}")
            return self.view_state()

        @ui.post("/api/masses")
        def masses(b):
            self._need()
            from model_crafter import urdf_builder as ub

            z = self.model.meshes()
            rho = materials()
            rows = []
            for L in self.model.spec["links"]:
                ids = [i for i in L["parts"] if f"v{i}" in z.files]
                if not ids:
                    rows.append({"link": L["name"], "parts": 0})
                    continue
                m, com, I, warn, _, _ = ub.inertial([(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in ids], rho.get(L.get("material") or "", 2700.0), L.get("mass_kg") or None)
                rows.append({"link": L["name"], "parts": len(ids), "mass_kg": round(float(m), 4), "com_mm": [round(float(x) * 1e3, 1) for x in com],
                             "inertia_diag": [float(f"{I[i, i]:.4g}") for i in range(3)], "warnings": warn})
            return {"links": rows, "total_kg": round(sum(r.get("mass_kg") or 0 for r in rows), 4)}

        @ui.post("/api/export")
        def export(b):
            self._need()
            if self.job.get("state") == "running":
                raise E("an export is running")
            ex.check_spec(self.model.spec)
            self.job = {"state": "running", "t0": time.time(), "log": []}

            def run():
                try:
                    r = ex.export(self.model, b.get("engine") or "auto", b.get("runner") or "none", float(b.get("chord") or 0.1), b.get("collision") or "parts",
                                  log=lambda s: (self.job["log"].append(s), self.ui.publish("job", {"state": "running", "log": s, "elapsed": time.time() - self.job["t0"]})))
                    self.job = {"state": "done", "result": r}
                except Exception as e:  # noqa: BLE001
                    self.job = {"state": "failed", "error": str(e)}
                self.ui.publish("job", self.job)

            threading.Thread(target=run, daemon=True).start()
            return {"job": {"state": "running"}}


def serve(step: Path, out: Path, host: str = "127.0.0.1", port: int = 8300, spec: Path | None = None, allowed_hosts=()) -> Crafter:
    m = Model(step, out)
    m.spec_from = Path(spec) if spec else None
    c = Crafter(m, host, port, allowed_hosts)
    c.ui.start()
    return c
