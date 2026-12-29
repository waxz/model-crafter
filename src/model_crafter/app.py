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
    GET  /api/design             the STEP as a SolidCraft design, for the page's SolidCraft view (design.py): its state, each part's placement
    POST /api/design             make it (SolidCraft's command line, once a STEP) -> event "design" as it goes
    GET  /api/design_file        the design (.sc)
    GET  /api/room               the memory free, GB (is there room to open the SolidCraft view ahead of the click?)
    POST /api/design_sync        {path, changed, moved, deleted, added}: what was changed in the view, put into the next STEP version
    POST /api/design_save        {path, index, count, data: base64}: the design as it is in the view, kept with the STEP open now
    GET  /solidcraft/...         SolidCraft's web editor (vendor/solidcraft-web, or $SOLIDCRAFT_WEB), on this port
    GET  /freecad/...            FreeCAD in the browser (vendor/freecad-web, or $FREECAD_WEB), on this port, for the page's FreeCAD view
    GET  /freecad-native/...     the window of the FreeCAD that runs on this machine (freecad_native.py), for the same view: its page, noVNC, /ws
    POST /api/freecad_start      {width, height, force}: that FreeCAD started, if it is not running (little: too little memory is left; force: all the same)
    POST /api/warm               the open STEP read ahead of an edit
    POST /api/freecad            {fn, args}: a function of web/freecad_view.py in it
    GET  /api/freecad_file       ?path: a changed part it wrote
    GET  /api/step_file          the open STEP itself, for that view
    POST /api/view_match         {path, bodies}: which of the robot's parts each part in that view is

The round trip: the STEP edited in SolidCraft and saved, then opened here (uploaded, opened by its path, or saved over the open
file: it is watched); the robot's links keep their parts (matched by name, volume and place: model.remap_parts) -> event "reloaded".
"""
from __future__ import annotations

import base64
import hashlib
import hmac
import json
import mimetypes
import os
import re
import secrets
import shutil
import threading
import time
import traceback
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

import numpy as np

from model_crafter import design as dsg
from model_crafter import export as ex
from model_crafter import freecad_native, solidcraft
from model_crafter.model import Model, auto_joints, clean_asset, clean_build, clean_collide, clean_correction, clean_frame, clean_inertial, clean_name, clean_part_mass, clean_reference, clean_tip, given_masses, links_from_subs, materials, new_joint, part_category, part_mass_model, parts_diff
from model_crafter.step_parts import same_scan, write_atomic
from model_crafter.worker import WORKER

WEB = Path(__file__).resolve().parent / "web"
REPO = Path(__file__).resolve().parents[2]


def solidcraft_web() -> Path | None:
    """SolidCraft's web build (a folder with index.html): $SOLIDCRAFT_WEB, or this repository's vendor/solidcraft-web."""
    for d in (os.environ.get("SOLIDCRAFT_WEB"), REPO / "vendor" / "solidcraft-web"):
        if d and (Path(d) / "index.html").is_file():
            return Path(d)
    return None


def freecad_web() -> Path | None:
    """freecad-web's files (a folder with freecad-gui.html): $FREECAD_WEB, or this repository's vendor/freecad-web."""
    for d in (os.environ.get("FREECAD_WEB"), REPO / "vendor" / "freecad-web"):
        if d and (Path(d) / "freecad-gui.html").is_file():
            return Path(d)
    return None


# FreeCAD needs shared memory, so its frame is isolated on its own (Chrome, Edge). A browser that cannot do that for one frame (Claude's
# browser pane) isolates the whole page: then the page and every frame and worker in it must say so (PAGE), viser's and SolidCraft's too
ISOLATED = {"Document-Isolation-Policy": "isolate-and-require-corp", "Cross-Origin-Opener-Policy": "same-origin",
            "Cross-Origin-Embedder-Policy": "require-corp", "Cross-Origin-Resource-Policy": "same-origin"}


PAGE = {"Cross-Origin-Opener-Policy": "same-origin", "Cross-Origin-Embedder-Policy": "credentialless", "Cross-Origin-Resource-Policy": "same-origin",
        "Content-Security-Policy": "frame-ancestors 'self'"}   # (shown inside no other site's page)


FREECAD_DOES = {"open", "again", "tick", "select", "show", "fit", "copies", "edit", "changes", "settle", "pose_on", "pose", "pose_off"}   # (of web/freecad_view.py, for the page)


def peer_account(client: tuple, port: int) -> tuple[int, int] | None:
    """(the account, the socket's inode) at the other end of a connection made on this machine, or None: not told (Linux only)."""
    import socket

    try:
        four = "." in client[0]
        ip = socket.inet_aton(client[0].removeprefix("::ffff:")) if four else socket.inet_pton(socket.AF_INET6, client[0])
        host = "".join(ip[k:k + 4][::-1].hex() for k in range(0, len(ip), 4)).upper()
        ends = {f"{host}:{client[1]:04X}"} | ({f"0000000000000000FFFF0000{host}:{client[1]:04X}"} if four else set())
        for f in ("/proc/net/tcp", "/proc/net/tcp6"):
            for line in Path(f).read_text().splitlines()[1:]:
                x = line.split()
                if x[1] in ends and x[2].endswith(f":{port:04X}"):
                    return int(x[7]), int(x[9])
    except (OSError, ValueError, IndexError):
        pass
    return None


def stranger(client: tuple, port: int) -> bool:
    """Another account of this machine (not this one's, nor root's: WSL and tunnels pass a browser's connections on as root)."""
    who = peer_account(client, port) if hasattr(os, "getuid") and is_local(client[0].removeprefix("::ffff:")) else None
    return who is not None and who[0] != os.getuid() and not (who[0] == 0 and who[1])


class _Body:
    """A request's body, counted as it is read: what a refused request leaves of it is thrown away, never read as another request."""

    def __init__(self, f, n: int):
        self.f, self.left = f, n

    def read(self, n: int = -1) -> bytes:
        d = self.f.read(self.left if n is None or n < 0 else min(n, self.left))
        self.left -= len(d)
        return d

    def __getattr__(self, k):
        return getattr(self.f, k)


def ws_accept(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()  # noqa: S324  (the websocket standard's)


def ws_pipe(sock, rfile, up) -> None:
    """A websocket (its handshake done; frames read from rfile) and a plain socket, joined: binary frames there, bytes here."""
    import socket

    sock.settimeout(None)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    lock = threading.Lock()

    def put(op: int, d: bytes) -> None:
        n = len(d)
        head = bytes([0x80 | op]) + (bytes([n]) if n < 126 else b"\x7e" + n.to_bytes(2, "big") if n < 65536 else b"\x7f" + n.to_bytes(8, "big"))
        with lock:
            sock.sendall(head + d)

    def down() -> None:
        try:
            while d := up.recv(1 << 18):
                put(2, d)
            put(8, b"\x03\xe8")
        except OSError:
            pass
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass

    t = threading.Thread(target=down, daemon=True)
    t.start()
    try:
        while len(b := rfile.read(2)) == 2:
            op, n = b[0] & 15, b[1] & 127
            if n > 125:
                n = int.from_bytes(rfile.read(2 if n == 126 else 8), "big")
            if not b[1] & 128 or n > 1 << 24:   # (a browser masks every frame; none is this big)
                break
            m, d = rfile.read(4), rfile.read(n)
            if len(d) < n:
                break
            if n:
                k = (m * (n // 4 + 1))[:n]
                d = (int.from_bytes(d, "big") ^ int.from_bytes(k, "big")).to_bytes(n, "big")
            if op == 8:
                break
            if op == 9:
                put(10, d)
            elif op in (0, 1, 2):
                up.sendall(d)
    except OSError:
        pass
    finally:
        try:
            up.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        t.join(5)
        up.close()


def _webui_class():
    """viser-webui's WebUI, also serving folders under a URL prefix, streamed (SolidCraft's editor: a 280 MB wasm)."""
    from http.client import HTTPConnection
    from http.server import ThreadingHTTPServer

    from viser_webui import WebUI
    from viser_webui import server as vs

    class UI(WebUI):
        key: str = ""   # asked for when the page can be reached from other machines (serve)
        mounts: dict = {}   # URL prefix -> what finds its folder now, or None (so an editor installed while this runs is there)

        def start(self):
            mounts = self.mounts

            class Handler(vs._Handler):
                ui = self

                def parse_request(h):  # noqa: N805
                    """A request with a body ends its connection: bytes a page hid behind a refused one are never taken for a request."""
                    h.rfile = getattr(h, "_whole", h.rfile)
                    if not super().parse_request():
                        return False
                    n = (h.headers.get("Content-Length") or "0").strip()
                    if not n.isdecimal() or h.headers.get("Transfer-Encoding") or len(h.headers.get_all("Content-Length") or []) > 1:
                        h.send_error(400, "a body with one Content-Length")   # (ends the connection)
                        return False
                    h._last = int(n) > 0
                    if h._last:
                        h.close_connection = True
                        h._whole, h.rfile = h.rfile, _Body(h.rfile, int(n))
                    return True

                def end_headers(h):  # noqa: N805
                    if getattr(h, "_last", False) and not any(x.lower().startswith(b"connection:") for x in getattr(h, "_headers_buffer", [])):
                        h.send_header("Connection", "close")
                    super().end_headers()

                def do_POST(h):  # noqa: N805
                    try:
                        super().do_POST()
                    finally:
                        if isinstance(h.rfile, _Body) and 0 < h.rfile.left <= 1 << 22:   # (read, so that the answer is not lost with the connection)
                            h.connection.settimeout(2)
                            try:
                                h.rfile.read()
                            except OSError:
                                pass

                def do_GET(h):  # noqa: N805
                    path = urlparse(h.path).path
                    for prefix, find in mounts.items():
                        if not path.startswith(prefix.rstrip("/")) or not (root := find()):
                            continue
                        if path == prefix.rstrip("/"):
                            return h._send(301, b"", "text/plain", {"Location": prefix})
                        if path.startswith(prefix):
                            if not h._guard():
                                return None
                            rel = unquote(path[len(prefix):])
                            if prefix == "/freecad-native/":
                                return h._native(root, rel)
                            if prefix == "/freecad/":
                                return h._freecad(root, rel)
                            return h._stream(root, rel or "index.html", PAGE)
                    if path in ("/", "/index.html"):
                        return h._send(200, h.ui.page(), "text/html; charset=utf-8", PAGE) if h._guard() else None
                    return super().do_GET()

                def _proxy(h):  # noqa: N805
                    """viser's files with PAGE's headers (its websocket as it was)."""
                    if h.headers.get("Upgrade", "").lower() == "websocket":
                        return super()._proxy()
                    at = f"127.0.0.1:{h.ui.viser.get_port()}"
                    ask = {k: v for k, v in h.headers.items() if k.lower() not in ("host", "connection", "x-viser-webui-proxy")}
                    con = HTTPConnection(at, timeout=20)
                    try:
                        con.request("GET", h.path[len("/viser"):] or "/", headers={**ask, "Host": at, "X-Viser-Webui-Proxy": h.ui.secret, "Connection": "close"})
                        r = con.getresponse()
                        body = r.read()
                    except OSError as e:
                        return h._send(502, f"3D view unavailable: {e}".encode(), "text/plain")
                    finally:
                        con.close()
                    h.send_response(r.status)
                    for k, v in r.getheaders():
                        if k.lower() not in ("connection", "transfer-encoding", "content-length", "date", "server"):
                            h.send_header(k, v)
                    for k, v in {**PAGE, "Content-Length": str(len(body))}.items():
                        h.send_header(k, v)
                    h.end_headers()
                    h.wfile.write(body)
                    return None

                def _guard(h, post=False):  # noqa: N805
                    """The key too, when there is one: once in the address (?key=...), then in a cookie the page's scripts cannot read."""
                    if not h.ui.key:
                        if not hasattr(h, "_stranger"):   # (once a connection)
                            h._stranger = stranger(h.client_address, h.server.server_address[1])
                        if h._stranger:
                            h.close_connection = True
                            h._send(403, b"This model-crafter belongs to another account of this machine.", "text/plain; charset=utf-8")
                            return False
                    else:
                        name = f"mc_key_{h.ui.port}"
                        jar = dict(x.strip().split("=", 1) for x in (h.headers.get("Cookie") or "").split(";") if "=" in x)
                        if not hmac.compare_digest(jar.get(name, "").encode(), h.ui.key.encode()):
                            h.close_connection = True
                            u = urlparse(h.path)
                            typed = (parse_qs(u.query).get("key") or [""])[0]
                            if h.command == "GET" and u.path == "/" and hmac.compare_digest(typed.encode(), h.ui.key.encode()):
                                if super()._guard(post):
                                    h._send(303, b"", "text/plain", {"Location": "/", "Set-Cookie": f"{name}={h.ui.key}; Path=/; HttpOnly; SameSite=Strict"})
                                return False
                            h._send(401, b"This model-crafter asks for its key: open the address it printed when it was started (...?key=...).", "text/plain; charset=utf-8")
                            return False
                    return super()._guard(post)

                def _native(h, root: Path, rel: str):  # noqa: N805
                    if rel == "ws":
                        return h._screen()
                    if rel == "":
                        return h._send(200, (WEB / "freecad_native.html").read_bytes().replace(b"{{TOKEN}}", h.ui.token.encode()), "text/html; charset=utf-8", PAGE)
                    return h._stream(root, rel.removeprefix("novnc/"), PAGE)

                def _screen(h):  # noqa: N805
                    """The page's websocket <-> the screen's socket, until one of them closes."""
                    key = h.headers.get("Sec-WebSocket-Key")
                    if h.headers.get("Upgrade", "").lower() != "websocket" or not key:
                        return h._json({"error": "a websocket"}, 400)
                    typed = (parse_qs(urlparse(h.path).query).get("token") or [""])[0]   # (the page's, as every POST has it)
                    if not h.headers.get("Origin") or not hmac.compare_digest(typed.encode(), h.ui.token.encode()):   # (a page always names itself; _guard has checked that it is this server's)
                        return h._send(403, b"forbidden", "text/plain")
                    try:
                        up = freecad_native.NATIVE.screen()
                    except RuntimeError as e:
                        return h._send(503, str(e).encode(), "text/plain; charset=utf-8")
                    h.close_connection = True
                    proto = {"Sec-WebSocket-Protocol": "binary"} if "binary" in h.headers.get("Sec-WebSocket-Protocol", "") else {}
                    h.protocol_version = "HTTP/1.1"
                    h.send_response(101)
                    for k, v in {"Upgrade": "websocket", "Connection": "Upgrade", "Sec-WebSocket-Accept": ws_accept(key), **proto}.items():
                        h.send_header(k, v)
                    h.end_headers()
                    h.wfile.flush()
                    ws_pipe(h.connection, h.rfile, up)
                    return None

                def _freecad(h, root: Path, rel: str):  # noqa: N805
                    if rel in ("", "freecad-gui.html"):   # its page, with ours beside it (web/freecad_bridge.js) before anything of its own runs
                        page = (root / "freecad-gui.html").read_text(encoding="utf-8")
                        bridge = (WEB / "freecad_bridge.js").read_text(encoding="utf-8")
                        at = page.lower().index("<head>") + 6
                        return h._send(200, f"{page[:at]}<script>{bridge}</script>{page[at:]}".encode(), "text/html; charset=utf-8", ISOLATED)
                    if rel == "am/fcweb_git.py":   # (its add-on manager would ask the internet for a git library at every start)
                        return h._json({"error": "not used here"}, 404)
                    if rel == "FreeCAD.data.gz":   # (asked for by this name, to be unpacked by the browser: as the project's own server does)
                        return h._stream(root, rel, ISOLATED, "gzip")
                    accept = h.headers.get("Accept-Encoding", "")
                    for ext, enc in ((".br", "br"), (".gz", "gzip")):
                        if enc in accept and (root / (rel + ext)).is_file():
                            return h._stream(root, rel, ISOLATED, enc, ext)
                    return h._stream(root, rel, ISOLATED)

                def _stream(h, root: Path, rel: str, extra: dict | None = None, encoding: str = "", ext: str = ""):  # noqa: N805
                    if "\0" in rel:
                        return h._json({"error": "not found"}, 404)
                    p = (root / rel).resolve()
                    if root.resolve() not in p.parents or not (p.is_file() or ext):
                        return h._json({"error": "not found"}, 404)
                    ctype = "application/wasm" if p.suffix == ".wasm" else (mimetypes.guess_type(str(p))[0] or "application/octet-stream")
                    p = p.with_name(p.name + ext)
                    size = p.stat()
                    tag = f'"{size.st_mtime_ns:x}-{size.st_size:x}{ext}"'   # (asked again at each start, sent only when it changed: 115 MB of FreeCAD)
                    same = h.headers.get("If-None-Match") == tag
                    h.send_response(304 if same else 200)
                    h.send_header("Content-Type", ctype)
                    if not same:
                        h.send_header("Content-Length", str(size.st_size))
                    h.send_header("Cache-Control", "no-cache")
                    h.send_header("ETag", tag)
                    for k, v in ({**(extra or {}), **({"Content-Encoding": encoding} if encoding else {})}).items():
                        h.send_header(k, v)
                    h.end_headers()
                    if same:
                        return None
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
COLLIDE_RGB = {"yes": (235, 125, 40), "no": (188, 194, 204), "ray": (215, 35, 45)}   # (a part that collides, one only seen, a sensor's beam)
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


CHECKING = "the check of the saved file"   # (busy with it: what needs the file waits for it, it is not refused)


class Crafter:
    def __init__(self, model: Model, host: str = "127.0.0.1", port: int = 8300, allowed_hosts=()):
        from viser_webui import ApiError, Views

        self.ApiError = ApiError
        self.model = model
        self.ui = _webui_class()(title="model-crafter", panel=WEB / "panel.html", static=WEB, host=host, port=port,
                        panel_width=540, allowed_hosts=list(allowed_hosts) or None)
        self.ui.mounts = {"/solidcraft/": solidcraft_web, "/freecad/": freecad_web, "/freecad-native/": freecad_native.novnc}
        self.ui.viser.gui.configure_theme(show_share_button=False, show_logo=False, dark_mode=True, brand_color=(58, 136, 238))   # (as the page: SolidCraft's look)
        self.ui.viser.scene.set_background_image(np.full((2, 2, 3), (46, 52, 64), dtype=np.uint8), format="png")
        self.view = _view_class()(_Scene(self.ui.viser), self)
        self.views = Views(self.ui, bounds=self._bounds)
        self.uploads: dict = {}   # {a file being sent, by whom: its next chunk}
        self.lock = threading.RLock()
        self.lock_take = threading.Lock()
        self.lock_chunks = threading.Lock()
        self.lock_busy = threading.Lock()
        self.checked = threading.Event()   # (not set: the edit seen in the page is not read back from its file yet)
        self.checked.set()
        self.busy = "opening the file"   # (what runs that nothing else may run beside: _begin)
        self.design_job = {"state": "none", "log": ""}
        self.design_bodies: dict = {}   # {STEP: the bodies of the design open in the page, after its edits}
        self.status = "reading the file…"
        self.loaded = False
        self.job = {"state": "idle"}
        self.asset_job = {"state": "idle"}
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

    def rev(self) -> str:
        """The robot as it is now, in short: a page saves its own only over the one it has read."""
        with self.lock:
            return hashlib.sha256(json.dumps([str(self.model.step), self.model.spec], sort_keys=True).encode()).hexdigest()[:16]

    def _same_file(self, b: dict) -> None:
        if b.get("of") and str(b["of"]) != str(self.model.step):   # (the parts' numbers are of the STEP the page shows)
            raise self.ApiError(f"changed elsewhere: another file was opened meanwhile ({self.model.step.name})", 409)

    def _robot(self, path: str):
        """A POST route that reads or changes the robot: only for the STEP the page shows; its answer has the robot's rev, the other tabs hear of a change."""
        def route(fn):
            def do(b):
                self._same_file(b)
                was = self.rev()
                out = fn(b)
                now = self.rev()
                if isinstance(out, dict) and out.get("spec") is not None:
                    out = {**out, "rev": now}
                if now != was:
                    self.ui.publish("spec", {"rev": now})
                return out
            return self.ui.post(path)(do)
        return route

    def _begin(self, what: str) -> None:
        """Only one of these at a time: opening a file, an edit, an export (each replaces or reads the robot and its files)."""
        self._settled()
        with self.lock_busy:
            if self.busy:
                raise self.ApiError(f"{self.busy} is running: try again when it is done")
            self.busy = what

    def _settled(self) -> None:
        """An edit's file that is being checked: waited for. Taken back, or its parts in another order: what was asked is not of these parts."""
        m = self.model
        if self.busy == CHECKING:
            self.checked.wait(300)
        if self.model is not m:
            raise self.ApiError("changed elsewhere: the file was opened anew meanwhile: look at it, and ask again", 409)

    def _end(self) -> None:
        self.busy = ""
        self.checked.set()

    def _load(self, model: Model | None = None, was: list | None = None, now: dict | None = None, had: bool = False, undone: dict | None = None,
              edited: bool = False, shown: bool = False, why: str = "") -> None:
        check = None
        try:
            self._load_it(model, was, now, had, undone, edited, shown, why)
            if shown and self.model is model and self.loaded and model.info.get("unchecked"):
                check = threading.Thread(target=self._check, args=(model,), daemon=True)
        finally:
            if check is not None and self.checked.is_set():
                self.checked.clear()
                self.busy = CHECKING   # (from the edit to its check: nothing gets in between)
                check.start()
            else:
                self._end()

    def _check(self, m: Model) -> None:
        """The file an edit wrote, read back while its parts are seen from memory: the same (then the parts' labels and numbers are taken from it),
        in another order (opened as it is in the file), or not readable (the edit is taken back)."""
        tmp = m.cache.with_name(m.cache.name + ".check")
        going = False   # (true: another file is being opened, which ends it)
        try:
            self._say(f"{len(m.parts)} parts · checking the saved file")
            shutil.rmtree(tmp, ignore_errors=True)
            try:
                WORKER.run({"do": "scan", "step": str(m.step), "out": str(tmp)})
                found = json.loads((tmp / "parts.json").read_text(encoding="utf-8"))
            except (RuntimeError, OSError, ValueError) as e:
                self._take_back(m, str(e))
                going = True
                return
            differs = same_scan(m.parts, found["parts"]) if found.get("stamp") == m.info.get("stamp") else "saved over meanwhile"
            if differs:
                print(f"{m.step.name} opened again from its file: {differs}", flush=True)
                shutil.rmtree(m.cache, ignore_errors=True)
                tmp.replace(m.cache)
                self.open_step(m.step, mine=True, edited=False)
                going = True
                return
            with self.lock:
                for p, q in zip(m.parts, found["parts"]):
                    p.update({k: q[k] for k in ("path", "exact", "vol_cm3", "kind", "ext_mm", "bbox_mm")})
                m.info.pop("unchecked", None)
                write_atomic(m.cache / "parts.json", json.dumps(m.info))
            self._say(f"{len(m.parts)} parts")
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            self._say(f"the saved file was not checked: {e}")
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
            if not going:
                self._end()

    def _take_back(self, m: Model, e: str) -> None:
        """An edit whose file cannot be read back: the version before it opened, with its robot; the robot as it was by now kept beside it."""
        hist = self._history()
        if not hist or hist[-1].get("after") != str(m.step):
            raise RuntimeError(e)
        last = hist.pop()
        kept = m.out / "steps" / f"{m.step.stem}.unsaved.robot.json"
        with self.lock:
            self.loaded = False   # (no change of the robot written over the one put back)
            if m.spec_file.is_file():
                write_atomic(kept, m.spec_file.read_text(encoding="utf-8"))
            if (snap := Path(last["robot"])).is_file():
                write_atomic(m.spec_file, snap.read_text(encoding="utf-8"))
            self._save_history(hist)
        self.loaded = True
        self.open_step(Path(last["before"]), mine=True, edited=False,
                       why=f"The edit ({last.get('summary') or 'an edit'}) is taken back: its file could not be read again ({e}). The robot as it was then: steps/{kept.name}")

    def _load_it(self, model, was, now, had: bool, undone: dict | None, edited: bool = False, shown: bool = False, why: str = "") -> None:
        """was: the parts before an edit made elsewhere (SolidCraft's editor in the page): what it changed is told with "loaded".
        had: a file is open: it stays open when this one cannot be read. undone: the edit that opening this one takes back.
        edited: this one is what an edit has just made (when it cannot be read, that edit is taken back; a file saved over from outside is not one)."""
        m, old = model or self.model, self.model
        read = self._file_stamp(m.step)
        said = why   # (told with this file: why it is opened)
        try:
            m.load(log=lambda s: self._say(s[-200:]), unchecked=shown)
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
            self._say(said or f"{len(m.parts)} parts")
            self.diff = None
            if was is not None:
                d = parts_diff(was, m.parts_with_middles(), now)
                self.diff = {**d, "file": m.step.name, "given": given_masses(m.spec, [c["id"] for c in d["changed"]])}
            self.ui.publish("loaded", {"report": m.remap_report, "file": m.step.name, "diff": self.diff, **({"failed": said} if said else {})})
            self._prune()
        except Exception as e:  # noqa: BLE001
            why = f"failed: {e}"
            if had and self.model is old:
                hist = self._history()
                taken = undone is not None
                if undone:
                    hist.append(undone)
                elif edited and hist and hist[-1].get("after") == str(m.step):   # (the edit's file: the robot as it was before the edit)
                    snap, taken = Path(hist.pop()["robot"]), True
                    if snap.is_file():
                        write_atomic(old.spec_file, snap.read_text(encoding="utf-8"))
                        old.load_spec()
                old.save_spec()   # (the open file's robot, as it is in memory)
                if taken:
                    self._save_history(hist)
                if m.step == old.step:   # (saved over with something that cannot be read: read again when it is saved again)
                    self._stamp = read
                self.loaded = True
                why = f"{m.step.name} could not be read, {old.step.name} stays open: {e}"
                self.ui.publish("loaded", {"report": None, "file": old.step.name, "failed": why})
            self._say(why)

    @staticmethod
    def _file_stamp(p: Path):
        try:
            st = p.stat()
            return (st.st_mtime_ns, st.st_size)
        except OSError:
            return None

    def open_step(self, step: Path, was: list | None = None, now: dict | None = None, mine: bool = False, undone: dict | None = None,
                  edited: bool | None = None, shown: bool = False, why: str = "") -> None:
        """Another STEP (or the open one, edited): read, and the robot's links carried over to its parts. edited: what an edit has just made
        (mine, and no undo). shown: its parts are there from memory (worker.py's "show"), the file is checked after. why: told with it."""
        step = Path(step).expanduser().resolve()
        if step.suffix.lower() not in (".step", ".stp") or not step.is_file():
            raise self.ApiError(f"not a STEP file: {step}")
        if not mine:   # (mine: the caller has begun already, an edit that goes on with this)
            self._begin(f"opening {step.name}")
        try:
            m = Model(step, self.model.out)
            self.sim_off()
        except Exception:
            self._end()
            raise
        self.sim = None
        self._mass_cache = {}
        had, self.loaded = self.loaded, False
        self._say(f"opening {step.name}")
        self.ui.publish("reloading", {"file": step.name})
        threading.Thread(target=self._load, args=(m, was, now, had, undone, mine and undone is None if edited is None else edited, shown, why), daemon=True).start()

    # ---------------------------------------------------------------- the disk
    def _versions(self) -> tuple[set, set]:
        """(the edits' STEP files that are the open one or in Undo Edit's list, those that are not: undone)."""
        used = {str(self.model.step)} | {str(h.get(k)) for h in self._history() for k in ("before", "after")}
        made = {str(f) for f in (self.model.out / "steps").glob("*") if re.fullmatch(r".+\.e\d+\.(step|stp)", f.name, re.I)}
        return used, made - used

    def _caches(self) -> dict:
        """{cache folder: the STEP it was read from}."""
        out = {}
        for f in (self.model.out / "cache").glob("*/parts.json"):
            try:
                out[f.parent] = str(json.loads(f.read_text(encoding="utf-8")).get("source"))
            except (OSError, ValueError):
                pass
        return out

    def _prune(self) -> None:
        """The meshes of the edits' older versions let go (made again when one is opened): the open one's stay, and those the next three Undo Edits need."""
        try:
            hist, steps = self._history(), self.model.out / "steps"
            keep = {str(self.model.step), *(str(h.get("before")) for h in hist[-3:])}
            for d, src in self._caches().items():
                if src not in keep and Path(src).parent == steps and re.search(r"\.e\d+\.(step|stp)$", src, re.I) and d != self.model.cache:
                    shutil.rmtree(d, ignore_errors=True)
        except (OSError, ValueError) as e:
            print(f"old meshes not removed: {e}", flush=True)

    def leftovers(self) -> list[Path]:
        """The files of undone edits: their STEP, the robot kept with it, its design and meshes. Nothing here opens them again."""
        _used, undone = self._versions()
        out = []
        for f in map(Path, sorted(undone)):
            out += [f, f.with_name(f"{f.stem}.before.robot.json"), self.model.out / "design" / f"{f.stem}.sc", self.model.out / "design" / f"{f.stem}.json"]
        return [f for f in out if f.is_file()] + [d for d, src in self._caches().items() if src in undone]

    def _history(self) -> list:
        f = self.model.out / "steps" / "edits.json"
        return json.loads(f.read_text(encoding="utf-8")) if f.is_file() else []

    def _save_history(self, hist: list) -> None:
        (self.model.out / "steps").mkdir(parents=True, exist_ok=True)
        write_atomic(self.model.out / "steps" / "edits.json", json.dumps(hist, indent=1))

    def _next_version(self) -> tuple[Path, Path]:
        """An edit's file, steps/NAME.eN.step (none there yet), and the robot as it is now, kept beside it for Undo Edit."""
        m, steps = self.model, self.model.out / "steps"
        steps.mkdir(parents=True, exist_ok=True)
        stem, n = re.sub(r"\.e\d+$", "", m.step.stem), len(self._history()) + 1
        while (dest := steps / f"{stem}.e{n}{m.step.suffix}").exists():
            n += 1
        snap = steps / f"{dest.stem}.before.robot.json"
        if m.spec_file.is_file():
            write_atomic(snap, m.spec_file.read_text(encoding="utf-8"))
        return dest, snap

    def _take_edited(self, part: Path) -> Path:
        """The open STEP, edited in SolidCraft's editor in the page: the next version (Undo Edit opens the one before), opened."""
        m = self.model
        dest, snap = self._next_version()
        part.replace(dest)
        hist = self._history()
        hist.append({"before": str(m.step), "after": str(dest), "robot": str(snap), "ops": [{"op": "solidcraft"}],
                     "summary": "edited in SolidCraft", "time": time.strftime("%Y-%m-%d %H:%M:%S")})
        self._save_history(hist)
        self.open_step(dest, was=m.parts_with_middles(), mine=True)
        return dest

    def _take_parts(self, ids: list[int]) -> dict:
        """The chosen parts written alone (assembly_edit.take), for the editor in the page -> its size and name."""
        self._settled()   # (the parts are found by their labels in the file)
        m = self.model
        ids = sorted({int(i) for i in ids})
        if not ids or any(m.part(i) is None for i in ids):
            raise self.ApiError("no such parts")
        steps = m.out / "steps"
        steps.mkdir(parents=True, exist_ok=True)
        dest = steps / "parts-to-edit.step"
        with self.lock_take:
            job = {"parts": {str(q["id"]): q["path"] for q in m.parts if "path" in q}, "ids": ids}
            try:
                res = WORKER.run({"do": "take", "step": str(m.step), "out": str(dest), "job": job})
            except RuntimeError as e:
                raise self.ApiError(str(e)) from None
            return {**res, "data": base64.b64encode(dest.read_bytes()).decode()}

    # ---------------------------------------------------------------- the design in the page's SolidCraft view
    def design_state(self) -> dict:
        m = self.model
        kept = dsg.find(m)
        bodies = self.design_bodies.get(str(m.step)) or (kept and kept["bodies"])
        if not bodies:
            return dict(self.design_job) if self.design_job.get("step") == str(m.step) else {"state": "none", "log": ""}
        paths, missing = dsg.placements(m, bodies)
        return {"state": "ready", "kept": bool(kept), "paths": paths, "missing": missing}

    def _make_design(self, m: Model) -> None:
        def say(s, state="running"):
            if self.model.step != m.step:
                return   # (another file is open by now: its own job is not written over by this one's)
            self.design_job = {"state": state, "log": str(s)[-300:], "step": str(m.step)}
            self.ui.publish("design", self.design_job)

        try:
            say("SolidCraft is reading the STEP on the server")
            solidcraft.prepare(m, say)
            say("ready", "ready")
        except Exception as e:  # noqa: BLE001
            say(e, "failed")

    def _edit(self, ops: list, change: dict | None = None) -> None:
        """The edit in a process of its own (OpenCascade can fail hard on a bad shape): the next STEP version, then opened.
        change: what was changed in the page's SolidCraft or FreeCAD view, the ops made from it (design.py)."""
        m, t0 = self.model, time.time()
        tell = lambda s, state="running", **k: self.ui.publish("edit", {**k, "state": state, "log": s, "elapsed": round(time.time() - t0, 1)})   # noqa: E731
        going = False   # (true: the new version is being opened, which ends it)
        try:
            if any("path" not in q for q in m.parts):
                raise RuntimeError("the parts have no placements: open the file again (it is read once more)")
            steps, hist = m.out / "steps", self._history()
            dest, snap = self._next_version()
            tell("editing the assembly")
            shapes = [o for o in ops if o.get("op") == "reshape"]   # (parts back from SolidCraft's editor in the page)
            was = m.parts_with_middles() if shapes else None
            res = WORKER.run({"do": "edit", "step": str(m.step), "out": str(dest), "job": {"parts": {str(q["id"]): q["path"] for q in m.parts}, "ops": ops}}, tell)
            if change is not None and not any(res.get(k) for k in ("deleted", "moved", "replaced", "inserted")):
                dest.unlink()   # (what was changed gave the same shapes)
                tell("the parts are as they were", "done", nothing=True)
                return
            if change is not None and "bodies" in change:
                self.design_bodies = {str(dest): dsg.bodies_after(m, change["bodies"], change["paths"], change, res)}
            if shapes and not (res.get("deleted") or res.get("moved") or res.get("replaced") or res.get("inserted")):
                raise RuntimeError("nothing was changed in the editor: the parts are as they were")
            try:   # (seen from memory at once: reading the file back takes most of the time, and is done after)
                WORKER.run({"do": "show", "step": str(dest), "out": str(Model(dest, m.out).cache)})
                shown = True
            except RuntimeError as e:
                print(f"{dest.name} read from its file: {e}", flush=True)
                shown = False
            with self.lock:   # (no change of the robot between this and the opening: it would be written over it)
                said = m.save_spec_after_edit(res.get("deleted") or [], res.get("moved") or {}, res.get("replaced") or [], res.get("now"))
                self.loaded = False
            summary = "; ".join(x for x in [f"{len(res['deleted'])} deleted" if res.get("deleted") else "", f"{len(res['moved'])} moved" if res.get("moved") else "",
                                             f"{len(res['replaced'])} {'reshaped in ' + (change or {}).get('editor', 'SolidCraft') if shapes else 'replaced'}" if res.get("replaced") else "", f"{len(res['inserted'])} inserted" if res.get("inserted") else ""] if x)
            hist.append({"before": str(m.step), "after": str(dest), "robot": str(snap), "ops": ops, "summary": summary, "robot_said": said, "time": time.strftime("%Y-%m-%d %H:%M:%S")})
            self._save_history(hist)
            tell(f"{summary or 'edited'} in {res.get('seconds')} s: opening the new version", "done", robot=said)
            self.loaded = True   # (as open_step finds it: a file is open)
            self.open_step(dest, was=was, now=res.get("now"), mine=True, shown=shown)
            going = True
        except Exception as e:  # noqa: BLE001
            self.loaded = True
            tell(str(e), "failed")
        finally:
            if change is not None:
                self._drop_sent(f for o in ops for f in [*(o.get("files") or {}).values(), o.get("step")] if f)
            if not going:
                self._end()

    @staticmethod
    def _warm(m) -> None:
        try:
            WORKER.run({"do": "hold", "step": str(m.step)})
        except RuntimeError:   # (the edit says it then)
            pass

    def _drop_sent(self, files) -> None:
        """The shapes the page's view sent for one edit (steps/view-N-TIME.step), done with. No other file: a path here comes from the page."""
        steps = (self.model.out / "steps").resolve()
        for f in {Path(f).resolve() for f in files}:
            if f.parent == steps and re.fullmatch(r"view-\d+-\d{8}-\d{6}\.step", f.name):
                f.unlink(missing_ok=True)

    def _watch(self) -> None:
        """The open STEP saved over (SolidCraft's desktop app, another CAD program): opened again once it stops changing."""
        self._stamp = None
        seen = None
        while True:
            time.sleep(2.0)
            if not self.loaded or self._stamp is None or self.busy:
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
            out |= {"joint": J, "rev": self.rev()}
            self.draw_arrows()
        self.ui.publish("picked", out)

    def draw_tint(self) -> None:
        """The parts' colours in the 3D view: by link (tint_on == "links" or True), the parts' own (bound, the STEP's, the link's:
        "colors"), whether they collide ("collide"), or by kind (off)."""
        tint = {}
        if self.tint_on in (True, "links"):
            for k, L in enumerate(self.model.spec["links"]):
                for pid in L["parts"]:
                    tint[pid] = LINK_RGB[k % len(LINK_RGB)]
        elif self.tint_on == "colors":
            for pid, hx in self.part_hex().items():
                tint[pid] = tuple(int(hx[k:k + 2], 16) for k in (1, 3, 5))
        elif self.tint_on == "collide":
            from model_crafter.asset import colliding
            from model_crafter.model import RAYS

            tint = {pid: COLLIDE_RGB["no" if h == "none" else "ray" if h in RAYS else "yes"] for pid, h in colliding(self.model).items()}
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
                    "spec": m.spec, "rev": self.rev(), "materials": materials(), "solidcraft": bool(solidcraft.cli()), "job": self.job,
                    "view": self.view_state(), "tint": self.tint_on, "arrows": self.arrows, "open_link": self.open_link,
                    "solidcraft_web": solidcraft_web() is not None, "uploads": 6, "freecad_web": freecad_web() is not None, "freecad_native": freecad_native.folder() is not None, "report": m.remap_report, "diff": getattr(self, "diff", None), "config": m.config}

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
                self.tint_on = mode if mode in ("links", "colors", "collide") else ("links" if b.get("on") is True else False)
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

        @self._robot("/api/spec")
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
                if b.get("rev") and b["rev"] != self.rev():   # (saved over by another tab, or an edit: this page has not seen it)
                    raise E("changed elsewhere: the robot was changed meanwhile (another tab?), and is shown as it is now; your last change is not in it", 409)
                self._same_file(b)
                self.model.spec = {"name": clean_name(s.get("name"), "robot"), "origin_mm": list(s.get("origin_mm") or [0, 0, 0]), "links": links, "colors": colors,
                                   "tip": clean_tip(s.get("tip"), names), "part_mass": clean_part_mass(s.get("part_mass"), valid),
                                   "collide": clean_collide(s.get("collide"), valid), "build": clean_build(s.get("build")), "asset": clean_asset(s.get("asset"), valid), "reference": clean_reference(s.get("reference"))}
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

        @self._robot("/api/motors")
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

        @self._robot("/api/reference")
        def reference(b):
            """{op: compare | agree | take | calibrate, path?, what?: [senses, facing, limits, masses]}: the robot against its reference URDF (the spec's,
            or path), the spec changed to agree with it, or the reference's whole robot taken over."""
            self._need()
            from model_crafter import review

            from model_crafter.reference import need_ref

            path = clean_reference(b.get("path")) or self.model.spec.get("reference")
            if not path:
                raise E("no reference URDF: type its path")
            try:
                file = need_ref(path)
            except ValueError as e:
                raise E(str(e)) from None
            if b.get("op") in ("take", "calibrate"):   # (seconds of work on the parts as they are numbered now: no edit meanwhile)
                self._begin("the robot being made from its reference")
                try:
                    return reference_robot(b["op"], path, file)
                finally:
                    self._end()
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

        def reference_robot(op, path, file):
            from model_crafter import review
            from model_crafter.reference import from_reference

            if op == "take":   # (the reference's robot: its links, joints, frames, limits, inertias; the STEP's parts its shapes)
                try:
                    spec, rep = from_reference(self.model, file, log=self._say)
                except ValueError as e:
                    raise E(str(e)) from None
                finally:
                    self._say(f"{len(self.model.parts)} parts")
                spec["reference"] = path
                self._new_spec(spec)
                return {"spec": self.model.spec, "report": rep, "compare": review.compare_spec(self.model.spec, self.link_masses(), file)}
            from model_crafter import calibrate   # (calibrate: the inertials given made corrections on what the parts weigh: the parts count again)

            spec = json.loads(json.dumps(self.model.spec))
            rows = calibrate.calibrate(self.model, spec)
            if not rows:
                raise E("no link has a given inertial: Take the reference's robot, or Make it agree → inertias, first")
            self._new_spec(spec)
            return {"spec": self.model.spec, "links": rows, "compare": review.compare_spec(self.model.spec, self.link_masses(), file)}

        @ui.get("/api/configs")
        def configs_list(q):
            """The builder configs that fit this STEP (configs.find), and the one the robot was loaded from."""
            self._need()
            from model_crafter import configs

            return {"configs": configs.find(self.model.step, self.model.parts), "current": self.model.config}

        @self._robot("/api/config")
        def config_load(b):
            """{path}: a builder config (robot.json) loaded into the open robot; the robot before it is kept beside it."""
            self._need()
            from model_crafter import configs

            self._begin("loading a config")
            try:
                with self.lock:
                    self.model.config = configs.load(self.model, Path(str(b.get("path") or "")), log=lambda s: None)
                self._new_spec(self.model.spec)
            except (ValueError, OSError) as e:
                raise E(str(e)) from None
            finally:
                self._end()
            return {"spec": self.model.spec, "config": self.model.config}

        @self._robot("/api/links_from_subs")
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

        @self._robot("/api/auto_joints")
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

        @ui.post("/api/take_parts")
        def take_parts(b):
            self._need()
            return self._take_parts(b.get("ids") or [])

        @ui.get("/api/design")
        def design(q):
            self._need()
            return self.design_state()

        @ui.post("/api/design")
        def design_make(b):
            self._need()
            if not solidcraft.cli():
                raise E("SolidCraft's command line is not installed: python tools/get_solidcraft.py --cli")
            st = self.design_state()
            if st["state"] in ("none", "failed") or (st["state"] == "ready" and not st["kept"]):
                self.design_bodies = {}
                self.design_job = {"state": "running", "log": "starting", "step": str(self.model.step)}
                threading.Thread(target=self._make_design, args=(self.model,), daemon=True).start()
                return dict(self.design_job)
            return st

        @ui.get("/api/room")
        def room(q):
            """GB of memory free, or null: the page starts the SolidCraft view ahead of the click only when there is plenty."""
            gb = freecad_native.room()
            return {"gb": None if gb is None else round(gb, 1)}

        @ui.get("/api/design_file")
        def design_file(q):
            from viser_webui import File

            self._need()
            kept = dsg.find(self.model)
            if not kept:
                raise E("no design of this STEP yet")
            return File(kept["sc"], f"{self.model.step.stem}.sc", "application/octet-stream")

        @ui.get("/api/step_file")
        def step_file(q):
            from viser_webui import File

            self._need()
            return File(self.model.step, self.model.step.name, "application/octet-stream")

        @ui.post("/api/freecad_start")
        def freecad_start(b):
            self._need()
            if not freecad_native.NATIVE.running and not b.get("force") and (gb := freecad_native.room()) is not None and gb < freecad_native.NEEDS:
                return {"little": round(gb, 1), "needs": freecad_native.NEEDS}
            try:
                return {"new": freecad_native.NATIVE.start((b.get("width") or 1600, b.get("height") or 900))}
            except (RuntimeError, OSError) as e:
                raise E(str(e)) from None

        @ui.post("/api/warm")
        def warm(b):
            """The open STEP read into the worker's memory now, before the edit that will need it (a change was made in the view)."""
            self._need()
            m = self.model
            if not self.busy and all("path" in q for q in m.parts):
                threading.Thread(target=self._warm, args=(m,), daemon=True).start()
            return {}

        @ui.post("/api/freecad")
        def freecad(b):
            self._need()
            fn, args = str(b.get("fn") or ""), b.get("args") if isinstance(b.get("args"), dict) else {}
            if fn not in FREECAD_DOES and not (fn == "check" and os.environ.get("MC_FREECAD_CHECK") == "1"):   # (check runs any Python: for the tests)
                raise E("unknown request")
            if fn in ("open", "again", "settle"):   # (always the STEP that is open here)
                args = {"path": str(self.model.step)}
            try:
                return {"value": freecad_native.NATIVE.call(fn, args)}
            except (RuntimeError, OSError) as e:
                raise E(str(e)) from None

        @ui.get("/api/freecad_file")
        def freecad_file(q):
            from viser_webui import File

            try:
                p = freecad_native.NATIVE.file(str(q.get("path") or ""))
            except RuntimeError as e:
                raise E(str(e)) from None
            return File(p, p.name, "application/octet-stream")

        def ours(b):   # (what the page sends is of the STEP open now)
            self._need()
            if str(b.get("path") or "") != str(self.model.step):
                raise E(f"another file was opened meanwhile ({self.model.step.name})")

        @ui.post("/api/view_match")
        def view_match(b):
            ours(b)
            try:
                paths, missing = dsg.placements(self.model, dsg.clean_bodies(b.get("bodies")))
            except (ValueError, KeyError, TypeError) as e:
                raise E(str(e)) from None
            return {"paths": paths, "missing": missing}

        @ui.post("/api/design_sync")
        def design_sync(b):
            ours(b)
            editor = "FreeCAD" if b.get("editor") == "freecad" else "SolidCraft"
            st = self.design_state()
            if editor == "SolidCraft" and st["state"] != "ready":
                raise E("no design of this STEP is open")
            change = {k: b.get(k) or [] for k in ("changed", "moved", "deleted", "added")}
            try:
                ops = dsg.ops(self.model, change)
            except (ValueError, KeyError, TypeError) as e:
                raise E(str(e)) from None
            if not ops:
                raise E("nothing was changed")
            change["editor"] = editor
            if editor == "SolidCraft":   # (FreeCAD tells its parts itself, after the edit: /api/view_match)
                change |= {"paths": st["paths"], "bodies": self.design_bodies.get(str(self.model.step)) or dsg.find(self.model)["bodies"]}
            self._begin("an edit")
            threading.Thread(target=self._edit, args=(ops, change), daemon=True).start()
            return {"edit": "running"}

        def chunk(to: Path, b: dict, k: int, n: int) -> Path:
            """The k-th of n pieces of a file being sent -> TO.SENDER.part (sender: the page's own word for this one: two tabs never write one file)."""
            who = re.sub(r"\W", "", str(b.get("sender") or ""))[:40]
            part = to.with_name(f"{to.name}.{who}.part" if who else f"{to.name}.part")
            part.parent.mkdir(parents=True, exist_ok=True)
            with self.lock_chunks:
                if k == 0:
                    for f in part.parent.glob("*.part"):   # (sendings broken off long ago)
                        if f != part and time.time() - f.stat().st_mtime > 86400:
                            f.unlink(missing_ok=True)
                    self.uploads[str(part)] = 0
                if self.uploads.get(str(part)) != k:
                    raise E("chunks out of order: send it again")
                with part.open("ab" if k else "wb") as f:
                    f.write(base64.b64decode(b.get("data") or ""))
                self.uploads[str(part)] = k + 1
                if k == n - 1:
                    self.uploads.pop(str(part), None)
            return part

        @ui.post("/api/design_save")
        def design_save(b):
            ours(b)
            k, n = int(b.get("index", 0)), int(b.get("count", 1))
            if not (0 <= k < n <= 400):
                raise E("chunk index out of range")
            part = chunk(self.model.out / "design" / "saving", b, k, n)
            if k == n - 1:
                bodies = self.design_bodies.get(str(self.model.step))
                if not bodies:
                    raise E("this design is not the one of the open STEP")
                dsg.keep(self.model, part, bodies)
            return {"received": k + 1, "of": n}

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
            if b.get("edited"):   # (the open STEP back from SolidCraft's editor in the page; path: the file it was given)
                self._need()
                if str(b.get("path") or "") != str(self.model.step):
                    raise E(f"another file was opened meanwhile ({self.model.step.name}): this edit is of {Path(str(b.get('path') or '?')).name}")
                self._settled()
                if self.busy:
                    raise E(f"{self.busy} is running: save it back when that is done")
            folder = self.model.out / "steps"
            part = chunk(folder / name, b, k, n)
            if k < n - 1:
                return {"received": k + 1, "of": n}
            if b.get("edited") and b.get("ids"):   # (some of its parts: put back into the assembly, then opened; event "edit" tells)
                dest = folder / f"{Path(name).stem}-{time.strftime('%Y%m%d-%H%M%S')}{Path(name).suffix}"
                part.replace(dest)
                self._begin("an edit")
                threading.Thread(target=self._edit, args=([{"op": "reshape", "ids": [int(i) for i in b["ids"]], "step": str(dest)}],), daemon=True).start()
                return {"received": n, "of": n, "edit": "running"}
            if b.get("edited"):
                self._begin("an edit")
                try:
                    return {"received": n, "of": n, "path": str(self._take_edited(part))}
                except Exception:
                    self._end()
                    raise
            stem, ext = Path(name).stem, Path(name).suffix
            dest = folder / f"{stem}-{time.strftime('%Y%m%d-%H%M%S')}{ext}"
            part.replace(dest)
            if b.get("keep"):   # (a part's shape for replace or insert: kept, not opened)
                return {"received": n, "of": n, "path": str(dest)}
            self.open_step(dest)
            return {"received": n, "of": n, "path": str(dest)}

        @self._robot("/api/edit")
        def edit(b):
            self._need()
            ops = [o for o in b.get("ops") or [] if isinstance(o, dict)]
            if not ops:
                raise E("edit: {ops: [...]}")
            self._begin("an edit")
            threading.Thread(target=self._edit, args=(ops,), daemon=True).start()
            return {"edit": "running"}

        @self._robot("/api/edit_undo")
        def edit_undo(b):
            self._need()
            self._settled()
            if self.busy:
                raise E(f"{self.busy} is running: try again when it is done")
            hist = self._history()
            if not hist:
                raise E("no edit to undo")
            last = hist.pop()
            if last.get("after") and Path(last["after"]) != self.model.step:   # (started again on another file: its robot is not that edit's)
                raise E(f"the last edit made {Path(last['after']).name}, and {self.model.step.name} is open: open that one to undo it")
            before, snap = Path(last["before"]), Path(last["robot"])
            if not before.is_file():
                raise E(f"the version before the edit is gone: {before}")
            self._begin("an undo")
            try:
                with self.lock:
                    self.loaded = False   # (no change of the robot written over the one put back)
                    if snap.is_file():
                        write_atomic(self.model.spec_file, snap.read_text(encoding="utf-8"))
                    self._save_history(hist)
                self.loaded = True
                self.open_step(before, mine=True, undone=last)
            except Exception:
                self.loaded = True
                self._end()
                raise
            return {"undone": last.get("summary")}

        @ui.get("/api/edits")
        def edits(q):
            return {"edits": self._history()}

        @ui.get("/api/leftovers")
        def leftovers(q):
            files = [f for x in self.leftovers() for f in (x.rglob("*") if x.is_dir() else [x]) if f.is_file()]
            return {"mb": round(sum(f.stat().st_size for f in files) / 1e6, 1), "files": [f.name for f in files if f.suffix.lower() in (".step", ".stp")]}

        @ui.post("/api/leftovers")
        def leftovers_gone(b):
            """The undone edits' files removed (no other: leftovers())."""
            self._need()
            self._begin("a clean-up")
            try:
                gone = self.leftovers()
                for f in gone:
                    shutil.rmtree(f, ignore_errors=True) if f.is_dir() else f.unlink(missing_ok=True)
            finally:
                self._end()
            return {"removed": len(gone)}

        @ui.get("/api/asset")
        def asset_where(q):
            """The STEP as a fixed asset of robotnode's world (asset.py): where it would go, the libraries here, the last one made."""
            from model_crafter import asset

            self._need()
            return {**asset.place(self.model, str(q.get("name") or ""), str(q.get("to") or "")), "libraries": [str(d) for d in asset.libraries()],
                    "own": str(self.model.out / "assets"), "job": self.asset_job}

        @ui.get("/api/collide")
        def collide_get(q):
            """What each part collides as: {parts: {id: how, none, beam, curtain}, own: the ones chosen}."""
            from model_crafter import asset

            self._need()
            return {"parts": {str(k): v for k, v in asset.colliding(self.model).items()}, "own": (self.model.spec.get("collide") or {}).get("parts") or {}}

        @ui.post("/api/asset")
        def asset_make(b):
            from model_crafter import asset

            self._need()
            self._same_file(b)
            at = asset.place(self.model, str(b.get("name") or ""), str(b.get("to") or ""))
            if not at["ok"]:
                raise E(at["why"])
            parts = b.get("parts")
            if parts is not None and not (isinstance(parts, list) and parts and all(isinstance(i, int) for i in parts)):
                raise E("parts: the parts to make it of, by their numbers")
            opts = {k: str(b[k]) for k in ("category", "kind", "description", "up", "origin", "collision", "detail") if b.get(k)}
            opts["joints"] = b.get("joints") is True
            opts["machine"] = (self.model.spec.get("asset") or {}).get("machine")
            if opts["joints"]:
                parts = None   # (the links' parts)
            turn = float(b.get("turn_deg") or 0)
            self._begin("an export")
            with self.lock:
                model = ex.frozen(self.model)
            t0 = time.time()
            self.asset_job = {"state": "running", "log": "starting"}

            def tell(s):
                self.asset_job = {"state": "running", "log": s, "elapsed": round(time.time() - t0, 1)}
                self.ui.publish("asset", self.asset_job)

            def run():
                try:
                    self.asset_job = {"state": "done", "result": asset.export_asset(model, at["name"], str(b.get("to") or ""), parts=parts, turn_deg=turn, log=tell, **opts)}
                except Exception as e:  # noqa: BLE001
                    if not isinstance(e, ValueError):
                        traceback.print_exc()
                    self.asset_job = {"state": "failed", "error": str(e) or type(e).__name__}
                finally:
                    self._end()
                self.ui.publish("asset", self.asset_job)

            threading.Thread(target=run, daemon=True).start()
            return {"job": self.asset_job}

        @ui.post("/api/export")
        def export(b):
            self._need()
            self._same_file(b)
            ex.check_spec(self.model.spec)
            try:
                ex.check_folder(self.model.out)
                ex.check_drive(b.get("runner") or "none", b.get("actuator") or "position", b.get("control") or "position")
            except ValueError as e:
                raise E(str(e)) from None
            if b.get("studio"):
                stt = ex.studio_folder_state(str(b["studio"]), str(b.get("workspace") or ""))
                if not stt["ok"]:
                    raise E(stt["why"])
                if Path(stt["path"]).resolve() == self.model.out:
                    raise E("this robot's own folder is that studio project already: Create URDF writes it, or choose another name")
            self._begin("an export")
            with self.lock:   # (the robot as it is now: what is changed while it is built is for the next export)
                model = ex.frozen(self.model)
            self.job = {"state": "running", "t0": time.time(), "log": []}
            log = self.job["log"]

            def run():
                try:
                    r = ex.export(model, b.get("engine") or "auto", b.get("runner") or "none", float(b.get("chord") or 0.1), b.get("collision") or "parts",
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
                finally:
                    self._end()
                self.ui.publish("job", self.job)

            threading.Thread(target=run, daemon=True).start()
            return {"job": {"state": "running"}}


def is_local(host: str) -> bool:
    import ipaddress

    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return host == "localhost"


def serve(step: Path, out: Path, host: str = "127.0.0.1", port: int = 8300, spec: Path | None = None, allowed_hosts=()) -> Crafter:
    m = Model(step, out)
    m.spec_from = Path(spec) if spec else None
    c = Crafter(m, host, port, allowed_hosts)
    if not is_local(host) or allowed_hosts or os.environ.get("MODEL_CRAFTER_KEY"):   # (the page opens, reads and writes files as you: from another machine only with the key)
        c.ui.key = os.environ.get("MODEL_CRAFTER_KEY") or secrets.token_urlsafe(18)
    c.ui.start()
    return c
