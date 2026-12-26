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
    GET  /api/step               the STEP open now (a download: to edit it in SolidCraft)
    POST /api/edit               {ops: [...]} the assembly edited on the server (assembly_edit.py: delete, move, replace, insert): a new
                                 STEP version written and opened, the robot's links carried over exactly -> event "edit" as it goes
    POST /api/edit_undo          the version before the last edit opened again, with the robot as it was then
    GET  /api/edits              the edits made (steps/edits.json)
    POST /api/upload             {name, index, count, data: base64}: an edited STEP in chunks; the last one opens it
    POST /api/open               {path}: a STEP on this computer opened instead (SolidCraft's desktop app saved it)
    GET  /solidcraft/...         SolidCraft's web editor (vendor/solidcraft-web, or $SOLIDCRAFT_WEB), on this port

The round trip: the STEP edited in SolidCraft and saved, then opened here (uploaded, opened by its path, or saved over the open
file: it is watched); the robot's links keep their parts (matched by name, volume and place: model.remap_parts) -> event "reloaded".
"""
from __future__ import annotations

import base64
import json
import mimetypes
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
from urllib.parse import unquote, urlparse

import numpy as np

from model_crafter import export as ex
from model_crafter import solidcraft
from model_crafter.model import Model, auto_joints, clean_name, links_from_subs, materials, new_joint

WEB = Path(__file__).resolve().parent / "web"
REPO = Path(__file__).resolve().parents[2]


def solidcraft_web() -> Path | None:
    """SolidCraft's web build (a folder with index.html): $SOLIDCRAFT_WEB, or this repository's vendor/solidcraft-web."""
    for d in (os.environ.get("SOLIDCRAFT_WEB"), REPO / "vendor" / "solidcraft-web"):
        if d and (Path(d) / "index.html").is_file():
            return Path(d)
    return None


def _webui_class():
    """viser-webui's WebUI, also serving folders under a URL prefix, streamed (SolidCraft's editor: a 280 MB wasm)."""
    from http.server import ThreadingHTTPServer

    from viser_webui import WebUI
    from viser_webui import server as vs

    class UI(WebUI):
        mounts: dict = {}

        def start(self):
            mounts = self.mounts

            class Handler(vs._Handler):
                ui = self

                def do_GET(h):  # noqa: N805
                    path = urlparse(h.path).path
                    for prefix, root in mounts.items():
                        if path == prefix.rstrip("/"):
                            return h._send(301, b"", "text/plain", {"Location": prefix})
                        if path.startswith(prefix):
                            if not h._guard():
                                return None
                            return h._stream(root, unquote(path[len(prefix):]) or "index.html")
                    return super().do_GET()

                def _stream(h, root: Path, rel: str):  # noqa: N805
                    p = (root / rel).resolve()
                    if root.resolve() not in p.parents or not p.is_file():
                        return h._json({"error": "not found"}, 404)
                    ctype = "application/wasm" if p.suffix == ".wasm" else (mimetypes.guess_type(str(p))[0] or "application/octet-stream")
                    h.send_response(200)
                    h.send_header("Content-Type", ctype)
                    h.send_header("Content-Length", str(p.stat().st_size))
                    h.send_header("Cache-Control", "no-cache")
                    h.end_headers()
                    with p.open("rb") as f:
                        while chunk := f.read(1 << 20):
                            h.wfile.write(chunk)
                    return None

            self._httpd = ThreadingHTTPServer((self.host, self.port), Handler)
            self._httpd.daemon_threads = True
            self.port = self._httpd.server_address[1]
            threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
            return self

    return UI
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
        from viser_webui import ApiError, Views

        self.ApiError = ApiError
        self.model = model
        self.ui = _webui_class()(title="model-crafter", panel=WEB / "panel.html", static=WEB, host=host, port=port,
                        panel_width=480, allowed_hosts=list(allowed_hosts) or None)
        web = solidcraft_web()
        self.ui.mounts = {"/solidcraft/": web} if web else {}
        self.view = _view_class()(_Scene(self.ui.viser), self)
        self.views = Views(self.ui, bounds=self._bounds)
        self.upload: dict = {}
        self.lock = threading.RLock()
        self.status = "reading the file…"
        self.loaded = False
        self.job = {"state": "idle"}
        self.tint_on = False
        self.arrows = "open"
        self.open_link = 0
        self._routes()
        threading.Thread(target=self._load, daemon=True).start()
        threading.Thread(target=self._watch, daemon=True).start()

    def _bounds(self):
        ids = list(self.view.shown) or [p["id"] for p in self.model.parts]
        P = [self.model.part(i) for i in ids if self.model.part(i)]
        if not P:
            return None
        bb = np.array([p["bbox_mm"] for p in P], float) * 1e-3
        return tuple(bb[:, :3].min(0)), tuple(bb[:, 3:].max(0))

    # ---------------------------------------------------------------- loading
    def _say(self, s: str) -> None:
        self.status = s
        self.ui.publish("status", {"text": s, "loaded": self.loaded})

    def _load(self, model: Model | None = None) -> None:
        m = model or self.model
        try:
            m.load(log=lambda s: self._say(s[-200:]))
            with self.lock:
                self.model = m
                self.view.load(m.cache)
                self.view.show([p["id"] for p in m.parts if p["id"] in m.meshed], isolate=False, frame=True)
                self.loaded = True
                self._stamp = self._file_stamp(m.step)
            self.draw_tint()
            self.draw_arrows()
            self._say(f"{len(m.parts)} parts")
            self.ui.publish("loaded", {"report": m.remap_report, "file": m.step.name})
        except Exception as e:  # noqa: BLE001
            self.loaded = model is None and self.loaded
            self._say(f"failed: {e}")

    @staticmethod
    def _file_stamp(p: Path):
        try:
            st = p.stat()
            return (st.st_mtime_ns, st.st_size)
        except OSError:
            return None

    def open_step(self, step: Path) -> None:
        """Another STEP (or the open one, edited): read, and the robot's links carried over to its parts."""
        step = Path(step).expanduser().resolve()
        if step.suffix.lower() not in (".step", ".stp") or not step.is_file():
            raise self.ApiError(f"not a STEP file: {step}")
        if self.job.get("state") == "running":
            raise self.ApiError("an export is running: open it when it is done")
        self.loaded = False
        self._say(f"opening {step.name}")
        self.ui.publish("reloading", {"file": step.name})
        threading.Thread(target=self._load, args=(Model(step, self.model.out),), daemon=True).start()

    def _history(self) -> list:
        f = self.model.out / "steps" / "edits.json"
        return json.loads(f.read_text(encoding="utf-8")) if f.is_file() else []

    def _edit(self, ops: list) -> None:
        """The edit in a process of its own (OpenCascade can fail hard on a bad shape): the next STEP version, then opened."""
        m, t0 = self.model, time.time()
        tell = lambda s, state="running": self.ui.publish("edit", {"state": state, "log": s, "elapsed": round(time.time() - t0, 1)})   # noqa: E731
        try:
            if any("path" not in q for q in m.parts):
                raise RuntimeError("the parts have no placements: open the file again (it is read once more)")
            steps = m.out / "steps"
            steps.mkdir(parents=True, exist_ok=True)
            hist = self._history()
            stem = re.sub(r"\.e\d+$", "", m.step.stem)
            dest = steps / f"{stem}.e{len(hist) + 1}{m.step.suffix}"
            n = len(hist) + 1
            while dest.exists():
                n += 1
                dest = steps / f"{stem}.e{n}{m.step.suffix}"
            snap = steps / f"{dest.stem}.before.robot.json"
            if m.spec_file.is_file():
                snap.write_text(m.spec_file.read_text(encoding="utf-8"), encoding="utf-8")
            job = steps / f"{dest.stem}.job.json"
            job.write_text(json.dumps({"parts": {str(q["id"]): q["path"] for q in m.parts}, "ops": ops}), encoding="utf-8")
            env = dict(os.environ)
            env["PYTHONPATH"] = os.pathsep.join([str(Path(__file__).resolve().parents[1]), env.get("PYTHONPATH", "")])
            tell("editing the assembly (reading the STEP: a few seconds to a minute)")
            p = subprocess.Popen([sys.executable, "-u", "-m", "model_crafter.assembly_edit", str(m.step), str(dest), str(job)],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
            res = None
            for line in p.stdout:
                line = line.strip()
                if line.startswith("RESULT "):
                    res = json.loads(line[7:])
                else:
                    line = re.sub(r"\x1b\[[0-9;]*m", "", line).strip()   # (OpenCascade's coloured messages)
                    if line and not line.startswith("*") and "Step File" not in line and "Statistic" not in line:
                        tell(line[-160:])
            p.wait()
            if not res or res.get("error"):
                raise RuntimeError((res or {}).get("error") or f"the edit stopped (exit {p.returncode})")
            m.save_spec_after_edit(res.get("deleted") or [], res.get("moved") or {})
            summary = "; ".join(x for x in [f"{len(res['deleted'])} deleted" if res.get("deleted") else "", f"{len(res['moved'])} moved" if res.get("moved") else "",
                                             f"{len(res['replaced'])} replaced" if res.get("replaced") else "", f"{len(res['inserted'])} inserted" if res.get("inserted") else ""] if x)
            hist.append({"before": str(m.step), "after": str(dest), "robot": str(snap), "ops": ops, "summary": summary, "time": time.strftime("%Y-%m-%d %H:%M:%S")})
            (steps / "edits.json").write_text(json.dumps(hist, indent=1), encoding="utf-8")
            tell(f"{summary or 'edited'} in {res.get('seconds')} s: opening the new version", "done")
            self.editing = False
            self.open_step(dest)
        except Exception as e:  # noqa: BLE001
            tell(str(e), "failed")
        finally:
            self.editing = False

    def _watch(self) -> None:
        """The open STEP saved over (SolidCraft's desktop app, another CAD program): opened again once it stops changing."""
        self._stamp = None
        seen = None
        while True:
            time.sleep(2.0)
            if not self.loaded or self._stamp is None:
                continue
            now = self._file_stamp(self.model.step)
            if now is None or now == self._stamp:
                seen = None
                continue
            if now != seen:   # (still being written: wait for it to settle)
                seen = now
                continue
            seen = None
            try:
                self.open_step(self.model.step)
            except Exception as e:  # noqa: BLE001
                self._say(f"the edited file could not be opened: {e}")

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
                    "view": self.view_state(), "tint": self.tint_on, "arrows": self.arrows, "open_link": self.open_link,
                    "solidcraft_web": bool(self.ui.mounts), "report": m.remap_report}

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
            from model_crafter.model import shared_depth, sub_of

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
                depth = shared_depth(self.model.parts)
                groups = {p["id"]: sub_of(p.get("group", ""), depth) for p in self.model.parts}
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

        @ui.get("/api/step")
        def step(q):
            from viser_webui import File

            return File(self.model.step, self.model.step.name, "application/step")

        @ui.post("/api/open")
        def open_(b):
            self.open_step(Path(str(b.get("path") or "")))
            return {}

        @ui.post("/api/upload")
        def upload(b):
            name = re.sub(r"[^\w\-. ]", "_", Path(str(b.get("name") or "edited.step")).name).strip() or "edited.step"
            if Path(name).suffix.lower() not in (".step", ".stp"):
                raise E("a STEP file (.step, .stp)")
            k, n = int(b.get("index", 0)), int(b.get("count", 1))
            if not (0 <= k < n <= 400):
                raise E("upload: chunk index out of range")
            folder = self.model.out / "steps"
            folder.mkdir(parents=True, exist_ok=True)
            part = folder / (name + ".part")
            if k == 0:
                self.upload = {"name": name, "next": 0}
            if self.upload.get("name") != name or self.upload.get("next") != k:
                raise E("upload: chunks out of order: send it again")
            with part.open("ab" if k else "wb") as f:
                f.write(base64.b64decode(b.get("data") or ""))
            self.upload["next"] = k + 1
            if k < n - 1:
                return {"received": k + 1, "of": n}
            stem, ext = Path(name).stem, Path(name).suffix
            dest = folder / f"{stem}-{time.strftime('%Y%m%d-%H%M%S')}{ext}"
            part.replace(dest)
            if b.get("keep"):   # (a part's shape for replace or insert: kept, not opened)
                return {"received": n, "of": n, "path": str(dest)}
            self.open_step(dest)
            return {"received": n, "of": n, "path": str(dest)}

        @ui.post("/api/edit")
        def edit(b):
            self._need()
            ops = [o for o in b.get("ops") or [] if isinstance(o, dict)]
            if not ops:
                raise E("edit: {ops: [...]}")
            if self.job.get("state") == "running" or getattr(self, "editing", False):
                raise E("an export or an edit is running")
            self.editing = True
            threading.Thread(target=self._edit, args=(ops,), daemon=True).start()
            return {"edit": "running"}

        @ui.post("/api/edit_undo")
        def edit_undo(b):
            self._need()
            hist = self._history()
            if not hist:
                raise E("no edit to undo")
            last = hist.pop()
            before, snap = Path(last["before"]), Path(last["robot"])
            if not before.is_file():
                raise E(f"the version before the edit is gone: {before}")
            if snap.is_file():
                self.model.spec_file.write_text(snap.read_text(encoding="utf-8"), encoding="utf-8")
            (self.model.out / "steps" / "edits.json").write_text(json.dumps(hist, indent=1), encoding="utf-8")
            self.open_step(before)
            return {"undone": last.get("summary")}

        @ui.get("/api/edits")
        def edits(q):
            return {"edits": self._history()}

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
