"""FreeCAD on this machine for the page's FreeCAD view: the program itself runs here, the page shows its window.

    NATIVE.start()                    FreeCAD (tools/get_freecad_native.py) on a screen of its own (TigerVNC's X server), if not running
    NATIVE.call(fn, args)             a function of web/freecad_view.py in FreeCAD's own Python -> what it returns
    NATIVE.screen()                   a connection to that screen (the page's noVNC speaks to it through app.py's websocket)
    NATIVE.stop()

Nothing listens on the network: the screen and FreeCAD's Python are Unix sockets in a folder only this user can open. FreeCAD and its
screen live in namespaces of their own (no root needed): other programs cannot reach the screen, and all of it ends with this process.
FreeCAD outlives the page (reload it, close it: what is not in the robot yet is still there), not the server.
"""
from __future__ import annotations

import atexit
import json
import os
import shlex
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from pathlib import Path

VIEW = Path(__file__).resolve().parent / "web" / "freecad_view.py"
BOOT = Path(__file__).resolve().parent / "web" / "freecad_boot.py"


def folder() -> Path | None:
    """Where tools/get_freecad_native.py put FreeCAD and the VNC tools (or $FREECAD_NATIVE), None without."""
    d = Path(os.environ.get("FREECAD_NATIVE") or Path.home() / ".local" / "share" / "model-crafter" / "native")
    return d if (d / "freecad" / "AppRun").is_file() and (d / "vnc" / "usr" / "bin" / "Xtigervnc").is_file() and shutil.which("unshare") else None


def novnc() -> Path | None:
    d = folder()
    return d / "vnc" / "usr" / "share" / "novnc" if d else None


NEEDS = 2.5   # GB: FreeCAD, its screen and the reBot are 1 GB, reading it again for the edit 0.8


_ROOM: dict = {"at": -1e9, "gb": None}
_ASKING = threading.Lock()


def room() -> float | None:
    """GB of memory left for programs (_room), asked at most every 3 s: in WSL each time starts a program of Windows'."""
    with _ASKING:
        if time.monotonic() - _ROOM["at"] > 3.0:
            _ROOM["gb"] = _room()
            _ROOM["at"] = time.monotonic()
        return _ROOM["gb"]


def _room() -> float | None:
    """GB of memory left for programs; in WSL Windows' own (when that is used up Windows ends WSL, with everything in it). None: not known."""
    try:
        if os.path.exists("/proc/sys/fs/binfmt_misc/WSLInterop") or os.environ.get("WSL_DISTRO_NAME"):
            exe = shutil.which("powershell.exe") or "/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe"
            r = subprocess.run([exe, "-NoProfile", "-NonInteractive", "-Command", "(Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory"],
                               capture_output=True, text=True, timeout=15, stdin=subprocess.DEVNULL)
            return int(r.stdout.strip()) / 2**20
        kb = {x.split(":")[0]: int(x.split()[1]) for x in Path("/proc/meminfo").read_text().splitlines()}
        return kb["MemAvailable"] / 2**20
    except (OSError, ValueError, KeyError, IndexError, subprocess.SubprocessError):
        return None


def drawing() -> dict:
    """How it draws: WSL's graphics card (the reBot turned: 27 ms a picture), else the processor (150 ms). $MC_FREECAD_GL=cpu: the processor."""
    if os.path.exists("/dev/dxg") and os.path.isdir("/usr/lib/wsl/lib") and os.environ.get("MC_FREECAD_GL") != "cpu":
        nv = {"MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA"} if os.path.exists("/usr/lib/wsl/lib/nvidia-smi") else {}
        return {"GALLIUM_DRIVER": "d3d12", "LIBGL_ALWAYS_SOFTWARE": "0", **nv}
    return {"LIBGL_ALWAYS_SOFTWARE": "1", "LP_NUM_THREADS": str(min(8, os.cpu_count() or 4))}


SCRIPT = """
exec 9<&0
mount -t overlay overlay -o lowerdir={vnc}/usr/bin:/usr/bin /usr/bin || exit 21
mkdir -p /tmp/.X11-unix; mount -t tmpfs -o mode=1777 tmpfs /tmp/.X11-unix || exit 22
LD_LIBRARY_PATH={vnc}/usr/lib/x86_64-linux-gnu {vnc}/usr/bin/Xtigervnc -displayfd 3 -rfbunixpath {dir}/screen -rfbunixmode 384 -rfbport -1 \\
  -SecurityTypes None -AlwaysShared -nolisten tcp -geometry {size} -depth 24 -desktop FreeCAD 3>{dir}/display 9<&- &
X=$!
for i in $(seq 100); do [ -s {dir}/display ] && break; kill -0 $X || exit 23; sleep 0.1; done
export DISPLAY=:$(cat {dir}/display)
unset WAYLAND_DISPLAY
{app} {boot} 9<&- &
F=$!
trap 'exit 0' TERM   # (process 1 of its own space: without this it takes no notice of the next line)
( cat <&9 >/dev/null; kill $$ ) &   # (the server is gone)
wait -n $X $F
"""


class Native:
    def __init__(self):
        self.p: subprocess.Popen | None = None
        self.dir: Path | None = None
        self.lock = threading.Lock()       # one request at a time
        self.starting = threading.Lock()

    @property
    def running(self) -> bool:
        return self.p is not None and self.p.poll() is None

    def log(self) -> str:
        try:
            lines = (self.dir / "log").read_text(errors="replace").splitlines()
        except (OSError, TypeError):
            return ""
        return " | ".join([x.strip() for x in lines if x.strip()][-4:])[-500:]

    def start(self, size=(1600, 900), seconds: float = 90.0) -> bool:
        """-> True: it was started now, False: it was running."""
        with self.starting:
            if self.running and (self.dir / "python").exists():
                return False
            self.stop()
            d = folder()
            if d is None:
                raise RuntimeError("FreeCAD is not installed here: python tools/get_freecad_native.py")
            self.dir = Path(tempfile.mkdtemp(prefix="mc-freecad-"))   # (0700)
            q = shlex.quote
            w, h = (max(400, min(5000, int(v))) for v in size)
            script = SCRIPT.format(vnc=q(str(d / "vnc")), dir=q(str(self.dir)), size=f"{w}x{h}", app=q(str(d / "freecad" / "AppRun")), boot=q(str(BOOT)))
            home = d / "settings"   # (settings of its own: a FreeCAD the user has keeps theirs)
            home.mkdir(exist_ok=True)
            env = {**os.environ, "MC_DIR": str(self.dir), "MC_VIEW": str(VIEW), "FREECAD_USER_HOME": str(home), "FREECAD_USER_DATA": str(home), "FREECAD_USER_TEMP": str(self.dir),
                   "QT_QPA_PLATFORM": "xcb", **drawing()}
            env.pop("PYTHONPATH", None)   # (FreeCAD has a Python of its own)
            env.pop("PYTHONHOME", None)
            with (self.dir / "log").open("w") as log:
                self.p = subprocess.Popen(["unshare", "--user", "--map-root-user", "--mount", "--pid", "--fork", "--kill-child", "--mount-proc", "bash", "-c", script],
                                          stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            t = time.monotonic()
            while not (self.dir / "python").exists():
                if self.p.poll() is not None or time.monotonic() - t > seconds:
                    code, why = self.p.poll(), self.log()
                    self.stop()
                    raise RuntimeError(f"FreeCAD did not start ({f'exit {code}' if code is not None else f'{seconds:.0f} s'}): {why}")
                time.sleep(0.1)
            return True

    def _connect(self, name: str) -> socket.socket:
        if not self.running:
            raise RuntimeError("FreeCAD is not running" + (f" (it ended: {self.log()})" if self.p is not None else ""))
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            s.connect(str(self.dir / name))
        except OSError as e:
            s.close()
            raise RuntimeError(f"FreeCAD does not answer: {e}") from None
        return s

    def screen(self) -> socket.socket:
        return self._connect("screen")

    def call(self, fn: str, args: dict | None = None, seconds: float = 600.0):
        with self.lock, self._connect("python") as s:
            s.settimeout(seconds)
            s.sendall(json.dumps({"fn": fn, "args": args or {}}).encode() + b"\n")
            got = bytearray()
            try:
                while not got.endswith(b"\n"):
                    b = s.recv(1 << 20)
                    if not b:
                        time.sleep(0.3)
                        raise RuntimeError("FreeCAD stopped while it worked on this" + ("" if self.running else f": {self.log()}"))
                    got += b
            except TimeoutError:
                raise RuntimeError(f"FreeCAD does not answer ({seconds:.0f} s)") from None
        r = json.loads(got)
        if not r["ok"]:
            raise RuntimeError(r["error"])
        return r["value"]

    def file(self, path: str) -> Path:
        """A file FreeCAD wrote for the page (nothing outside its folder)."""
        p = Path(path).resolve()
        if self.dir is None or p.parent != self.dir.resolve() or p.suffix != ".step" or not p.is_file():
            raise RuntimeError("not a file of the FreeCAD view")
        return p

    def stop(self) -> None:
        p, self.p, d, self.dir = self.p, None, self.dir, None
        if p is not None and p.poll() is None:
            p.stdin.close()
            try:
                p.wait(3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        if d is not None:
            shutil.rmtree(d, ignore_errors=True)


NATIVE = Native()
atexit.register(NATIVE.stop)
