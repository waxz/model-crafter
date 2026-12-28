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
    POST /api/reference          {op: compare | agree, path?, what?} -> the robot against its reference URDF, or made to agree
    POST /api/review             -> the robot reviewed: findings {level, step, title, detail, fix} (review.py)
    POST /api/masses             -> each link's mass, centre of mass, inertia (exact, from the STEP's solids)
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
import traceback
from pathlib import Path
from urllib.parse import unquote, urlparse

import numpy as np

from model_crafter import export as ex
from model_crafter import solidcraft
from model_crafter.model import Model, auto_joints, clean_build, clean_correction, clean_frame, clean_inertial, clean_name, clean_part_mass, clean_reference, clean_tip, links_from_subs, materials, new_joint, part_category, part_mass_model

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


HEX = re.compile(r"#[0-9a-fA-F]{6}")   # a colour bound to a part or a link
LINK_RGB = [(70, 120, 220), (230, 120, 50), (60, 170, 100), (200, 70, 150), (215, 180, 40), (50, 180, 195), (140, 100, 215), (175, 120, 80),
            (110, 150, 50), (225, 80, 90)]
# the standard views (Z up, as STEP assemblies mostly are): the direction from the parts to the camera, the camera's up
VIEWS = {"front": ((0, -1, 0), (0, 0, 1)), "back": ((0, 1, 0), (0, 0, 1)), "left": ((-1, 0, 0), (0, 0, 1)), "right": ((1, 0, 0), (0, 0, 1)),
         "top": ((0, 0, 1), (0, 1, 0)), "bottom": ((0, 0, -1), (0, -1, 0)), "iso": ((1, -1, 0.8), (0, 0, 1)), "iso2": ((-1, -1, 0.8), (0, 0, 1))}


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

        def axis_clicked(self, i, event):
            self.app.axis_picked(i, None, event, "axis")

        def _clicked(self, pid, event):
            if self.app.axis_pick and self.mode is None:   # picking an axis: a click on a part takes its axis nearest the click
                self.hits += 1
                self.app.axis_from_click(pid, event)
                return
            super()._clicked(pid, event)

    return View


class Crafter:
    def __init__(self, model: Model, host: str = "127.0.0.1", port: int = 8300, allowed_hosts=()):
        from viser_webui import ApiError, Views

        self.ApiError = ApiError
        self.model = model
        self.ui = _webui_class()(title="model-crafter", panel=WEB / "panel.html", static=WEB, host=host, port=port,
                        panel_width=540, allowed_hosts=list(allowed_hosts) or None)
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
        self.step_colors = None   # the STEP's colours (step_colors.py), read after the file
        self.arrows = "open"
        self.frames_on = "all"   # the links' origin frames in the 3D view: all, open, off
        self.open_link = 0
        self.pre_iso = None   # the parts shown before Isolate (Exit Isolation shows them again)
        self.sim = None   # the joint simulator (sim.JointSim), made on its first use
        self._mass_cache: dict = {}
        self.axis_pick = False   # a click on a part picks its axis nearest the click (instead of selecting the part)
        self.axis_shared = True
        self.last_axes: list = []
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
                self.pre_iso = None
                self.view.show([p["id"] for p in m.parts if p["id"] in m.meshed], isolate=False, frame=True)
                self.loaded = True
                self._stamp = self._file_stamp(m.step)
            self.step_colors = None
            threading.Thread(target=self._read_colors, daemon=True).start()
            threading.Thread(target=self._read_exact, daemon=True).start()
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
        self.sim_off()
        self.sim = None
        self._mass_cache = {}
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
        tell = lambda s, state="running", **k: self.ui.publish("edit", {**k, "state": state, "log": s, "elapsed": round(time.time() - t0, 1)})   # noqa: E731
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
            said = m.save_spec_after_edit(res.get("deleted") or [], res.get("moved") or {}, res.get("replaced") or [])
            summary = "; ".join(x for x in [f"{len(res['deleted'])} deleted" if res.get("deleted") else "", f"{len(res['moved'])} moved" if res.get("moved") else "",
                                             f"{len(res['replaced'])} replaced" if res.get("replaced") else "", f"{len(res['inserted'])} inserted" if res.get("inserted") else ""] if x)
            hist.append({"before": str(m.step), "after": str(dest), "robot": str(snap), "ops": ops, "summary": summary, "robot_said": said, "time": time.strftime("%Y-%m-%d %H:%M:%S")})
            (steps / "edits.json").write_text(json.dumps(hist, indent=1), encoding="utf-8")
            tell(f"{summary or 'edited'} in {res.get('seconds')} s: opening the new version", "done", robot=said)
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
        ex = v.explode_state
        return {"selected": list(v.selected), "shown": list(v.shown), "mode": v.mode, "see_through": v.see_through,
                "isolated": self.pre_iso is not None, "exploded": bool(ex.get("amount") or ex.get("parts"))}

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
        """The parts' colours in the 3D view: by link (tint_on == "links" or True), the parts' own (bound, the STEP's, the link's:
        "colors"), or by kind (off)."""
        tint = {}
        if self.tint_on in (True, "links"):
            for k, L in enumerate(self.model.spec["links"]):
                for pid in L["parts"]:
                    tint[pid] = LINK_RGB[k % len(LINK_RGB)]
        elif self.tint_on == "colors":
            for pid, hx in self.part_hex().items():
                tint[pid] = tuple(int(hx[k:k + 2], 16) for k in (1, 3, 5))
        self.view.set_tint(tint)

    def part_hex(self) -> dict:
        """{part id: #rrggbb}: every part's colour as the URDF will have it (a part in no link: the STEP's)."""
        from model_crafter.model import part_colors

        step = self.step_colors or {}
        out = {pid: (c.get("hex") or "#b4b9c3") for pid, c in step.items()}
        out.update({pid: c["hex"] for pid, c in part_colors(self.model, self.model.spec, step).items()})
        return out

    def _read_colors(self) -> None:
        try:
            self.step_colors = self.model.step_colors(log=self._say)
        except Exception as e:  # noqa: BLE001
            self.step_colors = {}
            self._say(f"the STEP's colours not read: {e}")
        self.ui.publish("colors", self.colors_state())
        if self.tint_on == "colors":
            self.draw_tint()

    def colors_state(self) -> dict:
        step = self.step_colors
        if step is None:
            return {"ready": False}
        return {"ready": True, "parts": {str(k): v["hex"] for k, v in step.items() if v.get("hex")},
                "faces": {str(k): len(v["faces"]) for k, v in step.items() if v.get("faces")},
                "face_colors": sorted({h for v in step.values() for h in v["faces"].values()})}

    def draw_arrows(self) -> None:
        items = []
        for k, L in enumerate(self.model.spec["links"]):
            J = L.get("joint")
            if not L.get("parent") or not J or J.get("type") == "fixed":
                continue
            if self.arrows == "all" or (self.arrows == "open" and k == self.open_link):
                items.append({"axis": J["axis"], "origin_mm": J["origin_mm"], "label": J["name"], "active": k == self.open_link, "parts": L["parts"]})
        items += self.frame_items()
        self.view.show_axes(items)

    def frame_items(self) -> list:
        """The links' origin frames as the URDF will have them (x red, y green, z blue): every link's (frames_on "all"), the open one's
        larger and named; the tool frame (tcp) on the end effector. "open": the open link's only; "off": none."""
        from model_crafter.frames import chain_end, frame_matrix

        spec, out, mode = self.model.spec, [], getattr(self, "frames_on", "all")
        if mode == "off":
            return out
        base = spec["links"][0].get("frame")
        tip = spec.get("tip") or {}
        end = tip.get("link") or chain_end(spec)
        for k, L in enumerate(spec["links"]):
            if mode == "open" and k != self.open_link:
                continue
            at = (L["joint"] or {}).get("origin_mm") if L.get("parent") else (spec.get("origin_mm") or [0, 0, 0])
            try:
                R = frame_matrix(L["frame"], L.get("joint")) if L.get("frame") else frame_matrix(base)
            except ValueError:
                continue
            big = k == self.open_link
            out.append({"R": R.tolist(), "origin_mm": at, "label": L["name"] if big else "", "parts": L["parts"], "scale": 1.0 if big else 0.55,
                        "axis_labels": big})
            if L["name"] == end and (tip.get("point_mm") is not None or tip.get("frame")):
                Rt = frame_matrix(tip["frame"]) if tip.get("frame") else R
                out.append({"R": Rt.tolist(), "origin_mm": tip.get("point_mm") if tip.get("point_mm") is not None else at, "label": "tcp", "parts": L["parts"],
                            "scale": 0.7, "axis_labels": False})
        return out

    # ---------------------------------------------------------------- the robot's links and the joint simulator
    def part_links(self) -> dict:
        """{part id: link name}: a part in no link (a screw left out) goes with the link holding most of its own assembly's parts."""
        links = self.model.spec["links"]
        groups = {pid: L["name"] for L in links for pid in L["parts"]}
        votes: dict = {}
        for p in self.model.parts:
            if p["id"] in groups:
                v = votes.setdefault(p.get("group", ""), {})
                v[groups[p["id"]]] = v.get(groups[p["id"]], 0) + 1
        for p in self.model.parts:
            if p["id"] not in groups:
                g, v = p.get("group", ""), None
                while v is None:
                    v = votes.get(g)
                    if not g:
                        break
                    g = g.rsplit("/", 1)[0].rstrip() if "/" in g else ""
                groups[p["id"]] = max(v, key=v.get) if v else "(none)"
        return groups

    def mass_parts(self) -> list:
        """The robot's parts (those in links) for the Mass dialog: category, exact volume, own material / fill / mass, its mass now."""
        spec, rho = self.model.spec, materials()
        pm, ex = spec.get("part_mass") or {}, self.exact_now()
        link_of = {pid: L for L in spec["links"] for pid in L["parts"]}
        out = []
        for pid, L in link_of.items():
            p = self.model.part(pid)
            if not p:
                continue
            vol = ex[pid][0] * 1e6 if pid in ex else float(p.get("vol_cm3") or 0)   # cm³
            e = pm.get(str(pid)) or {}
            kg = e.get("kg") or vol * 1e-6 * rho.get(e.get("material") or L.get("material") or "", 2700.0) * float(e.get("fill") or 1.0)
            out.append({"id": pid, "name": p["name"], "group": p.get("group", ""), "category": part_category(p), "link": L["name"], "kind": p.get("kind"),
                        "vol_cm3": round(vol, 3), "own": e, "kg": round(float(kg), 5), "link_material": L.get("material")})
        return out

    def exact_now(self) -> dict:
        """The exact masses when they are read already ({} until then: the reading runs in the background after the file)."""
        ex = getattr(self.model, "_exact", None)
        return ex or {}

    def _read_exact(self) -> None:
        try:
            self.model.exact_mass(log=self._say)
        except Exception as e:  # noqa: BLE001
            self._say(f"exact masses: {e}")
        self._mass_cache = {}
        self._sim_sync()

    def link_masses(self) -> dict:
        """{link: (kg, centre of mass m, as built)} from the STEP's solids (exact; the meshes until they are read) and each link's
        material or typed mass (kept per link)."""
        from model_crafter import calibrate
        from model_crafter import urdf_builder as ub

        z, out = self.model.meshes(), {}
        for L in self.model.spec["links"]:
            pm = self.model.spec.get("part_mass") or {}
            key = (tuple(L["parts"]), L.get("material"), L.get("mass_kg"), bool(self.exact_now()), tuple(str(pm.get(str(i))) for i in L["parts"]),
                   str(L.get("inertial")), str(L.get("correction")))
            if self._mass_cache.get(L["name"], (None,))[0] != key:
                ids = [i for i in L["parts"] if f"v{i}" in z.files]
                if ids:
                    ex = self.exact_now()
                    dens, kgs = part_mass_model(self.model.spec)(L, ids)
                    m, com, *_ = ub.inertial([(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in ids], dens, L.get("mass_kg") or None,
                                             [ex.get(i) for i in ids] if ex else None, kgs)
                    m, com, _ = calibrate.add(L, m, com, np.eye(3))
                    val = (float(m), [float(x) for x in com])
                    if L.get("inertial"):   # (given: the reference's)
                        val = (float(L["inertial"]["mass"]), [float(x) * 1e-3 for x in L["inertial"]["com_mm"]])
                else:
                    val = (0.0, [0.0, 0.0, 0.0])
                self._mass_cache[L["name"]] = (key, val)
            out[L["name"]] = self._mass_cache[L["name"]][1]
        return out

    def _sim_poses(self, T: dict, axes: bool) -> None:
        pl = self.sim_parts
        poses = {pid: T[n] for pid, n in pl.items() if n in T and not np.allclose(T[n], np.eye(4), atol=1e-9)}
        self.view.set_poses(poses, axes=axes)

    def sim_on(self) -> None:
        from model_crafter.sim import JointSim

        if self.view.offsets:   # the parts as built first (no explosion)
            self.view.explode({}, 0.0)
        self.sim_parts = self.part_links()
        if self.sim is None:
            self.sim = JointSim(self.model.spec, self.link_masses(), self._sim_poses, lambda st: self.ui.publish("sim", st))
        else:
            self.sim.rebuild(self.model.spec, self.link_masses())
        self.sim.start()

    def sim_off(self, as_built: bool = True) -> None:
        """The simulator stopped; the parts back as built (its joints at 0 next time)."""
        if self.sim is not None:
            self.sim.stop()
            if as_built:
                for j in self.sim.joints:
                    j["q"] = j["target"] = j["v"] = 0.0
                self.sim.mode = "idle"
        if self.view.poses:
            self.view.set_poses(None)
        if self.sim is not None:
            self.ui.publish("sim", self.sim.state())

    def _sim_sync(self) -> None:
        """The robot changed: the running simulator takes the new chain (its joints kept by name)."""
        if self.sim is not None and self.sim.running:
            self.sim_parts = self.part_links()
            self.sim.rebuild(self.model.spec, self.link_masses())
            self._sim_poses(self.sim.poses(), True)
            self.ui.publish("sim", self.sim.state())

    # ---------------------------------------------------------------- an axis picked in the 3D view
    def axis_picked(self, i, pid, event, via: str, dist=None) -> None:
        sp = getattr(event, "screen_pos", None)
        self.ui.publish("axis_picked", {"i": i, "part": pid, "via": via, "dist_mm": None if dist is None else round(dist * 1000, 2),
                                        "screen": list(sp) if sp else None})

    def axis_from_click(self, pid: int, event) -> None:
        """The axis nearest the click's ray, among those of the parts shown (where they are drawn: moved by the exploded view);
        the clicked part's own axes count as 40 % nearer. Nearest: the distance between the two lines, plus how far past the
        axis's ends the nearest point lies. None when the nearest is further than 6 % of what is shown (a click far from any)."""
        o, d = np.asarray(event.ray_origin, float), np.asarray(event.ray_direction, float)
        d = d / (np.linalg.norm(d) or 1.0)
        shown = set(self.view.shown)
        box = self._box(list(shown) or [pid])
        reach = 0.06 * float(np.linalg.norm(box[1] - box[0])) if box else 0.03
        best = None
        for a in self.last_axes:
            mine = pid in a["parts"]
            if (self.axis_shared and len(a["parts"]) < 2) or not (mine or any(i in shown for i in a["parts"])):
                continue
            host = pid if mine else next(i for i in a["parts"] if i in shown)
            P = self.view.placement(host)
            c = P[:3, :3] @ (np.asarray(a["origin_mm"], float) * 1e-3) + P[:3, 3]
            u = P[:3, :3] @ np.asarray(a["axis"], float)
            u = u / (np.linalg.norm(u) or 1.0)
            w0, bb = c - o, float(np.dot(u, d))
            dd, e, den = float(np.dot(u, w0)), float(np.dot(d, w0)), 1.0 - bb * bb
            s_, t_ = (0.0, e) if den < 1e-9 else ((bb * e - dd) / den, (e - bb * dd) / den)
            dist = float(np.linalg.norm(w0 + s_ * u - t_ * d)) + max(0.0, abs(s_) - float(a.get("length_mm") or 0) * 1e-3 / 2)
            score = dist * (0.6 if mine else 1.0)
            if best is None or score < best[0]:
                best = (score, a["i"], dist)
        if best is not None and best[2] > reach:
            best = None
        self.axis_picked(best[1] if best else None, pid, event, "part", best[2] if best else None)

    # ---------------------------------------------------------------- the camera
    def _box(self, ids):
        """The box (m) round the parts `ids` where they are drawn (moved by the exploded view)."""
        lo, hi = [], []
        for i in ids:
            p = self.model.part(i)
            if not p or not p.get("bbox_mm"):
                continue
            b = np.asarray(p["bbox_mm"], float) * 1e-3
            P = self.view.placement(i)
            corners = np.array([[x, y, z] for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])]) @ P[:3, :3].T + P[:3, 3]
            lo.append(corners.min(0))
            hi.append(corners.max(0))
        if not lo:
            return None
        return np.min(lo, axis=0), np.max(hi, axis=0)

    def _cam(self):
        cl = list(self.view.server.get_clients().values())
        if cl:
            c = cl[0].camera
            return np.asarray(c.position, float), np.asarray(c.look_at, float), np.asarray(c.up_direction, float), float(getattr(c, "fov", 0.9) or 0.9)
        cam = self.view.server.initial_camera
        return np.asarray(cam.position, float), np.asarray(cam.look_at, float), np.array([0.0, 0.0, 1.0]), 0.9

    def aim(self, ids, name: str = "keep") -> None:
        """The camera on the parts `ids`, from the view `name` (VIEWS) or, with "keep", from where it looks now, at a distance
        that fits them in."""
        box = self._box(ids) if ids else None
        if box is None:
            return
        lo, hi = box
        c, r = (lo + hi) / 2, max(float(np.linalg.norm(hi - lo)) / 2, 0.02)
        pos, at, up, fov = self._cam()
        if name == "keep":
            d = pos - at
            d = d / np.linalg.norm(d) if np.linalg.norm(d) > 1e-9 else np.array(VIEWS["iso"][0], float)
        else:
            d, up = np.asarray(VIEWS[name][0], float), np.asarray(VIEWS[name][1], float)
            d = d / np.linalg.norm(d)
        dist = r / np.sin(min(max(fov, 0.3), 2.5) / 2) * 1.05
        self.ui.set_camera(tuple(c + d * dist), tuple(c), up=tuple(up))
        cam = self.view.server.initial_camera
        cam.position, cam.look_at = tuple(c + d * dist), tuple(c)

    def nudge(self, op: str, way: str, deg: float, factor: float) -> None:
        """Turn the camera about the point it looks at (left, right: about the up direction; up, down: about its own right),
        roll it, or zoom (factor < 1: closer)."""
        pos, at, up, _ = self._cam()
        v = pos - at
        if op == "zoom":
            self.ui.set_camera(tuple(at + v * max(0.05, min(factor, 20.0))), tuple(at), up=tuple(up))
            return
        n = lambda x: x / (np.linalg.norm(x) or 1.0)  # noqa: E731
        fwd = n(-v)
        right = n(np.cross(fwd, up))

        def rot(x, k, a):   # Rodrigues: x about the unit axis k by a radians
            return x * np.cos(a) + np.cross(k, x) * np.sin(a) + k * np.dot(k, x) * (1 - np.cos(a))

        a = np.radians(deg)
        if op == "roll":
            self.ui.set_camera(tuple(pos), tuple(at), up=tuple(rot(up, fwd, a)))
            return
        if way in ("left", "right"):
            k = n(up)
            v2 = rot(v, k, a if way == "left" else -a)
            up2 = up
        else:
            k = right
            s = 1 if way == "up" else -1
            v2, up2 = rot(v, k, s * a), rot(up, k, s * a)
        self.ui.set_camera(tuple(at + v2), tuple(at), up=tuple(n(up2)))

    def _new_spec(self, spec: dict) -> None:
        """Another robot in the open one's place: saved, drawn, its masses and motion made again."""
        self.sim_off()
        with self.lock:
            self.model.spec = spec
            self.model.save_spec()
        self.sim, self._mass_cache, self.open_link = None, {}, 0
        self.draw_tint()
        self.draw_arrows()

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
                    "solidcraft_web": bool(self.ui.mounts), "report": m.remap_report, "config": m.config}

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
            elif op == "show":   # exactly these shown (Show All: the isolation ends)
                self.pre_iso = None
                v.show([i for i in ids if i in meshed], isolate=False, frame=bool(b.get("frame")))
            elif op == "isolate":
                if self.pre_iso is None:
                    self.pre_iso = list(v.shown)
                v.show([i for i in ids if i in meshed], isolate=False, frame=False)
                self.aim(ids, "keep")
            elif op == "exit_isolate":
                if self.pre_iso is not None:
                    back, self.pre_iso = self.pre_iso, None
                    v.show(sorted(set(back) | {i for i in v.shown}), isolate=False, frame=False)
                    self.aim(list(v.shown), "keep")
            elif op == "hide":
                v.show([i for i in v.shown if i not in ids], isolate=False, frame=False)
            elif op == "add":
                v.show(sorted(set(v.shown) | {i for i in ids if i in meshed}), isolate=False, frame=False)
            elif op == "zoom":
                if ids or v.shown:
                    self.aim(ids or list(v.shown), "keep")
            elif op == "see":
                v.set_see_through(bool(b.get("on")))
            elif op == "tint":
                mode = b.get("mode")
                self.tint_on = mode if mode in ("links", "colors") else ("links" if b.get("on") is True else False)
                self.draw_tint()
            elif op == "arrows":
                self.arrows = b.get("mode") if b.get("mode") in ("off", "open", "all") else "open"
                if "open_link" in b:
                    self.open_link = int(b["open_link"])
                if "frames" in b:   # (the links' origin frames: all, the open one, none)
                    self.frames_on = b["frames"] if b["frames"] in ("all", "open", "off") else "all"
                self.draw_arrows()
            else:
                raise E(f"view: unknown op {op}")
            return self.view_state()

        @ui.post("/api/axes")
        def axes(b):
            self._need()
            self.last_axes = self.model.axes(float(b.get("min_d_mm", 4)), bool(b.get("small")))
            return {"axes": self.last_axes}

        @ui.post("/api/axis_pick")
        def axis_pick(b):
            """{on, shared}: while on, a click on a part picks its axis nearest the click (event axis_picked), not the part."""
            self._need()
            self.axis_pick, self.axis_shared = bool(b.get("on")), bool(b.get("shared", True))
            return {"on": self.axis_pick}

        @ui.post("/api/axes_show")
        def axes_show(b):
            self._need()
            self.view.show_candidates([x for x in b.get("lines") or [] if isinstance(x, dict)][:200])
            return {}

        @ui.post("/api/camera")
        def camera(b):
            """{op: orient (name: front back left right top bottom iso; on: sel | shown) | turn (dir: left right up down; deg)
            | roll (deg) | zoom (factor) | fit}"""
            self._need()
            op = b.get("op")
            ids = list(self.view.selected) if b.get("on") == "sel" and self.view.selected else list(self.view.shown)
            if op == "orient":
                name = str(b.get("name"))
                if name not in VIEWS:
                    raise E("orient: " + ", ".join(VIEWS))
                self.aim(ids, name)
            elif op == "fit":
                self.aim(ids, "keep")
            elif op in ("turn", "roll", "zoom"):
                self.nudge(op, str(b.get("dir", "left")), float(b.get("deg", 90)), float(b.get("factor", 0.8)))
            else:
                raise E(f"camera: unknown op {op}")
            return {}

        @ui.post("/api/colors")
        def colors(b):
            """The STEP's colours (read after the file: ready false until then) and every part's colour as the URDF will have it."""
            self._need()
            st = self.colors_state()
            if st["ready"]:
                st["effective"] = {str(k): v for k, v in self.part_hex().items()}
            return st

        @ui.post("/api/studio_check")
        def studio_check(b):
            """{folder, workspace (default: $STUDIO_EXAMPLES)}: where a studio export would write, and whether it may; the workspaces on
            this machine and the projects in the chosen one, to pick from."""
            st = ex.studio_folder_state(str(b.get("folder") or ""), str(b.get("workspace") or ""))
            ws = ex.studio_workspace(str(b.get("workspace") or ""))
            st["workspace"] = str(ws) if ws else None
            st["workspaces"] = [str(w) for w in ex.studio_workspaces()]
            st["projects"] = ex.studio_projects(ws) if ws else []
            return st

        @ui.post("/api/sim")
        def sim(b):
            """The joint simulator: {op: on | off (as built) | target {targets: {joint: deg or mm}} | home | halt | random | sweep
            | speed {speed} | state}."""
            self._need()
            op = b.get("op", "state")
            if op == "off":
                self.sim_off()
                return self.sim.state() if self.sim else {"running": False, "joints": []}
            if op != "state" or self.sim is None:
                if self.sim is None or not self.sim.running:
                    self.sim_on()
            S = self.sim
            if op == "target":
                S.command({str(k): v for k, v in (b.get("targets") or {}).items()})
            elif op == "home":
                S.home()
            elif op == "halt":
                S.halt()
            elif op == "random":
                S.randomise()
            elif op == "sweep":
                S.sweep()
            elif op == "speed":
                S.speed = float(min(4.0, max(0.05, float(b.get("speed", 1.0)))))
            elif op not in ("on", "state"):
                raise E(f"sim: unknown op {op}")
            return S.state()

        @ui.post("/api/explode")
        def explode(b):
            self._need()
            if float(b.get("amount", 0) or 0) > 0 or float(b.get("parts", 0) or 0) > 0:
                self.sim_off()   # (one or the other: the joints moved, or the parts pulled apart)
            by = "links" if b.get("by") == "links" else "subs"
            from model_crafter.model import shared_depth, sub_of

            parents = axes = None
            if by == "links":
                links = self.model.spec["links"]
                groups = self.part_links()
                parents = {L["name"]: L.get("parent") for L in links}
                axes = {L["name"]: (np.asarray(L["joint"]["origin_mm"], float) * 1e-3, np.asarray(L["joint"]["axis"], float))
                        for L in links if L.get("parent") and L.get("joint")}
            else:
                depth = shared_depth(self.model.parts)
                groups = {p["id"]: sub_of(p.get("group", ""), depth) for p in self.model.parts}
            self.view.explode(groups, min(3.0, max(0.0, float(b.get("amount", 0)))), min(3.0, max(0.0, float(b.get("parts", 0)))), parents, axes, {}, by)
            if b.get("fit"):
                self.aim(list(self.view.shown), "keep")
            return self.view_state()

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
                              "joint": ({**new_joint(k), **J, "name": clean_name(J.get("name"), f"j{k}")} if J else None),
                              "color": L.get("color") if HEX.fullmatch(str(L.get("color") or "")) else None, "frame": clean_frame(L.get("frame")), "inertial": clean_inertial(L.get("inertial")),
                              "correction": clean_correction(L.get("correction"))})
            colors = {str(int(k)): v.lower() for k, v in (s.get("colors") or {}).items() if int(k) in valid and HEX.fullmatch(str(v))}
            with self.lock:
                self.model.spec = {"name": clean_name(s.get("name"), "robot"), "origin_mm": list(s.get("origin_mm") or [0, 0, 0]), "links": links, "colors": colors,
                                   "tip": clean_tip(s.get("tip"), names), "part_mass": clean_part_mass(s.get("part_mass"), valid),
                                   "build": clean_build(s.get("build")), "reference": clean_reference(s.get("reference"))}
                self.model.save_spec()
            if "open_link" in b:
                self.open_link = int(b["open_link"])
            self.draw_tint()
            self.draw_arrows()
            self._sim_sync()
            return {"spec": self.model.spec}

        @ui.post("/api/review")
        def review_now(b):
            """The robot's definition reviewed (review.py): what is wrong or doubtful, the step it belongs to and its fix."""
            self._need()
            from model_crafter import review

            axes = self.last_axes or self.model.axes(4.0, False)
            with self.lock:
                spec = self.model.spec
            return {"findings": review.review_spec(self.model, spec, self.link_masses(), axes)}

        @ui.post("/api/motors")
        def motors_api(b):
            """{op: list | set | auto, joint?, motor?}: the actuator library's motors, the one each joint's bore holds (by its part's name),
            and a joint's motor set (its torque, speed, the motor parts' mass; the drive file's armature, friction, damping)."""
            self._need()
            from model_crafter import motors

            axes = self.last_axes or self.model.axes(4.0, False)
            op = b.get("op") or "list"
            if op in ("set", "auto"):
                with self.lock:
                    spec = self.model.spec
                    if op == "auto":
                        for jn, sg in motors.suggest(self.model, spec, axes).items():
                            if sg.get("motor"):
                                motors.apply(spec, self.model, jn, sg["motor"], axes)
                    else:
                        motors.apply(spec, self.model, str(b.get("joint")), b.get("motor") or None, axes)
                    spec["part_mass"] = clean_part_mass(spec.get("part_mass"), {p["id"] for p in self.model.parts})
                    self.model.save_spec()
                self._mass_cache = {}
                self._sim_sync()
            cat = motors.catalog()
            joints = {L["joint"]["name"]: L["joint"].get("motor") for L in self.model.spec["links"] if L.get("joint") and L.get("parent")}
            pre = {j: motors.preset(m) for j, m in joints.items() if m}
            return {"catalog": cat, "suggest": motors.suggest(self.model, self.model.spec, axes) if cat else {}, "joints": joints,
                    "presets": {j: {k: p[k] for k in ("name", "ratio", "peak_torque", "rated_torque", "armature", "friction", "damping", "mass", "estimated", "source")}
                                for j, p in pre.items() if p},
                    "library": bool(cat), "spec": self.model.spec if op != "list" else None}

        @ui.post("/api/reference")
        def reference(b):
            """{op: compare | agree | take | calibrate, path?, what?: [senses, facing, limits, masses]}: the robot against its reference URDF (the spec's,
            or path), the spec changed to agree with it, or the reference's whole robot taken over."""
            self._need()
            from model_crafter import review

            from model_crafter.reference import from_reference, need_ref

            path = clean_reference(b.get("path")) or self.model.spec.get("reference")
            if not path:
                raise E("no reference URDF: type its path")
            try:
                file = need_ref(path)
            except ValueError as e:
                raise E(str(e)) from None
            if b.get("op") == "take":   # (the reference's robot: its links, joints, frames, limits, inertias; the STEP's parts its shapes)
                try:
                    spec, rep = from_reference(self.model, file, log=self._say)
                except ValueError as e:
                    raise E(str(e)) from None
                finally:
                    self._say(f"{len(self.model.parts)} parts")
                spec["reference"] = path
                self._new_spec(spec)
                return {"spec": self.model.spec, "report": rep, "compare": review.compare_spec(self.model.spec, self.link_masses(), file)}
            if b.get("op") == "calibrate":   # (the inertials given made corrections on what the parts weigh: the parts count again)
                from model_crafter import calibrate

                spec = json.loads(json.dumps(self.model.spec))
                rows = calibrate.calibrate(self.model, spec)
                if not rows:
                    raise E("no link has a given inertial: Take the reference's robot, or Make it agree → inertias, first")
                self._new_spec(spec)
                return {"spec": self.model.spec, "links": rows, "compare": review.compare_spec(self.model.spec, self.link_masses(), file)}
            if b.get("op") == "agree":
                with self.lock:
                    spec, done = review.make_agree(self.model.spec, self.link_masses(), file, list(b.get("what") or []))
                    spec["reference"] = path
                    self.model.spec = spec
                    self.model.save_spec()
                self._mass_cache = {}
                self.draw_arrows()
                self._sim_sync()
                return {"spec": self.model.spec, "done": done, "compare": review.compare_spec(self.model.spec, self.link_masses(), file)}
            c = review.compare_spec(self.model.spec, self.link_masses(), file)
            for r in c["rows"]:
                r["limits"] = [list(x) if x else None for x in r["limits"]]
            return {"compare": c}

        @ui.get("/api/configs")
        def configs_list(q):
            """The builder configs that fit this STEP (configs.find), and the one the robot was loaded from."""
            self._need()
            from model_crafter import configs

            return {"configs": configs.find(self.model.step, self.model.parts), "current": self.model.config}

        @ui.post("/api/config")
        def config_load(b):
            """{path}: a builder config (robot.json) loaded into the open robot; the robot before it is kept beside it."""
            self._need()
            from model_crafter import configs

            if self.job.get("state") == "running":
                raise E("an export is running: load it when it is done")
            try:
                with self.lock:
                    self.model.config = configs.load(self.model, Path(str(b.get("path") or "")), log=lambda s: None)
            except (ValueError, OSError) as e:
                raise E(str(e)) from None
            self._new_spec(self.model.spec)
            return {"spec": self.model.spec, "config": self.model.config}

        @ui.post("/api/links_from_subs")
        def from_subs(b):
            self._need()
            with self.lock:
                try:
                    self.model.spec["links"] = links_from_subs(self.model, bool(b.get("skip_small", True)))
                except ValueError as e:
                    raise E(str(e)) from None
                self.model.save_spec()
            self.draw_tint()
            self.draw_arrows()
            self._sim_sync()
            return {"spec": self.model.spec}

        @ui.post("/api/auto_joints")
        def auto(b):
            self._need()
            with self.lock:
                said = auto_joints(self.model, self.model.axes(float(b.get("min_d_mm", 4)), False))
                self.model.save_spec()
            self.draw_arrows()
            self._sim_sync()
            return {"spec": self.model.spec, "said": said}

        @ui.post("/api/pick")
        def pick(b):
            self._need()
            k = b.get("link")
            if k is not None:
                self.sim_off()   # (faces are picked on the parts as built)
            self.view.set_pick(None if k is None else f"jax{int(k)}")
            return self.view_state()

        @ui.post("/api/masses")
        def masses(b):
            self._need()
            from model_crafter import calibrate
            from model_crafter import urdf_builder as ub

            z = self.model.meshes()
            rows = []
            for L in self.model.spec["links"]:
                ids = [i for i in L["parts"] if f"v{i}" in z.files]
                if not ids:
                    rows.append({"link": L["name"], "parts": 0})
                    continue
                ex = self.model.exact_mass(log=self._say)   # (waits for the exact masses: a few seconds the first time)
                dens, kgs = part_mass_model(self.model.spec)(L, ids)
                m, com, I, warn, _, _ = ub.inertial([(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in ids], dens, L.get("mass_kg") or None,
                                                    [ex.get(i) for i in ids] if ex else None, kgs)
                own = m
                m, com, I = calibrate.add(L, m, com, I)
                if L.get("inertial"):   # (given: the reference's)
                    m, com, I = float(L["inertial"]["mass"]), np.asarray(L["inertial"]["com_mm"], float) * 1e-3, np.asarray(L["inertial"]["I"], float)
                    warn = list(warn) + [f"given: {L['inertial'].get('from') or 'typed'}"]
                rows.append({"link": L["name"], "parts": len(ids), "mass_kg": round(float(m), 4), "com_mm": [round(float(x) * 1e3, 1) for x in com],
                             "given": bool(L.get("inertial")), "correction_kg": round(float(m - own), 4) if L.get("correction") and not L.get("inertial") else None,
                             "inertia_diag": [float(f"{I[i, i]:.4g}") for i in range(3)], "warnings": warn})
            return {"links": rows, "total_kg": round(sum(r.get("mass_kg") or 0 for r in rows), 4),
                    "source": "exact, from the STEP's solids" if self.model.exact_mass() else "from the meshes", "parts": self.mass_parts()}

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
            try:
                ex.check_drive(b.get("runner") or "none", b.get("actuator") or "position", b.get("control") or "position")
            except ValueError as e:
                raise E(str(e)) from None
            if b.get("studio"):
                stt = ex.studio_folder_state(str(b["studio"]), str(b.get("workspace") or ""))
                if not stt["ok"]:
                    raise E(stt["why"])
            self.job = {"state": "running", "t0": time.time(), "log": []}
            log = self.job["log"]

            def run():
                try:
                    r = ex.export(self.model, b.get("engine") or "auto", b.get("runner") or "none", float(b.get("chord") or 0.1), b.get("collision") or "parts",
                                  colors=b.get("colors", True) is not False, studio=(b.get("studio") or None), workspace=(b.get("workspace") or None),
                                  actuator=b.get("actuator") or "position", control=b.get("control") or "position",
                                  detail=b.get("detail") or "normal", reference=(b.get("reference") or "").strip() or None,
                                  log=lambda s: (self.job["log"].append(s), self.ui.publish("job", {"state": "running", "log": s, "elapsed": time.time() - self.job["t0"]})))
                    self.job = {"state": "done", "result": r}
                except Exception as e:  # noqa: BLE001
                    tb = traceback.extract_tb(e.__traceback__)[-1]   # (where it stopped, and what it had done: kept with the error)
                    self.job = {"state": "failed", "error": str(e) or type(e).__name__, "log": log, "elapsed": round(time.time() - self.job["t0"], 1),
                                "where": f"{type(e).__name__} in {Path(tb.filename).name}:{tb.lineno} ({tb.name})"}
                    try:
                        (self.model.out / "export-failed.log").write_text("\n".join([time.strftime("%Y-%m-%d %H:%M:%S"), *log, "", traceback.format_exc()]), encoding="utf-8")
                        self.job["file"] = str(self.model.out / "export-failed.log")
                    except OSError:
                        pass
                self.ui.publish("job", self.job)

            threading.Thread(target=run, daemon=True).start()
            return {"job": {"state": "running"}}


def serve(step: Path, out: Path, host: str = "127.0.0.1", port: int = 8300, spec: Path | None = None, allowed_hosts=()) -> Crafter:
    m = Model(step, out)
    m.spec_from = Path(spec) if spec else None
    c = Crafter(m, host, port, allowed_hosts)
    c.ui.start()
    return c
