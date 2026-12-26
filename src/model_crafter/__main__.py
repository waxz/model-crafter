"""model-crafter FILE.step [--out DIR] [--port 8300]: a STEP assembly's parts in the browser, made into a robot (URDF).

The parts are read and meshed once (DIR/cache), the robot's definition is DIR/robot.json (saved as it is edited), the export writes
DIR/robot/ (URDF, meshes, a robotnode config) and DIR/project.yaml (robot-studio opens DIR). DIR: ./<file>_robot by default.
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="model-crafter", description=__doc__.split("\n")[0])
    ap.add_argument("step", help="the STEP assembly (.step, .stp)")
    ap.add_argument("--out", help="the output folder (default: ./<file>_robot)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8300)
    ap.add_argument("--spec", help="start from this robot definition (robot.json, or robot-studio's cad_robot.json) when DIR has none")
    ap.add_argument("--allowed-hosts", default="", help="names the page may also be reached by (a reverse proxy, a tunnel), comma separated")
    a = ap.parse_args(argv)
    from model_crafter.app import serve

    step = Path(a.step).expanduser()
    out = Path(a.out).expanduser() if a.out else Path.cwd() / f"{step.stem}_robot"
    c = serve(step, out, a.host, a.port, a.spec, [h for h in a.allowed_hosts.split(",") if h.strip()])
    print(f"model-crafter: {c.ui.url}  ({step.name} -> {out})", flush=True)
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        c.ui.stop()
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
