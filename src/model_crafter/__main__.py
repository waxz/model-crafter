"""model-crafter FILE.step [--out DIR] [--port 8300]: a STEP assembly's parts in the browser, made into a robot (URDF).
   model-crafter build FILE.step --spec robot.json --out DIR: the URDF made again, the same way, without the page.

The parts are read and meshed once (DIR/cache), the robot's definition is DIR/robot.json (saved as it is edited), the export writes
DIR/robot/ (URDF, meshes, a robotnode config) and DIR/project.yaml (robot-studio opens DIR). DIR: ./<file>_robot by default.
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path


def build(argv) -> int:
    """model-crafter build STEP --spec robot.json --out DIR: the URDF made again without the page, with the builder's options the
    robot's file keeps (its "build": engine, detail, collision, simulator, drives, controller; its reference URDF compared)."""
    ap = argparse.ArgumentParser(prog="model-crafter build", description=build.__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("--spec", required=True, help="robot.json (or a robot folder's <name>.model-crafter.json, or robot-studio's cad_robot.json)")
    ap.add_argument("--out", required=True, help="the output folder (its cache is made once)")
    ap.add_argument("--studio", help="also write it into robot-studio's examples, in this folder")
    a = ap.parse_args(argv)
    import json
    import shutil

    from model_crafter.export import export
    from model_crafter.model import Model

    m = Model(Path(a.step).expanduser(), Path(a.out).expanduser())
    m.out.mkdir(parents=True, exist_ok=True)
    if Path(a.spec).expanduser().resolve() != m.spec_file.resolve():
        shutil.copy2(Path(a.spec).expanduser(), m.spec_file)
    m.load(log=print)
    b = m.spec.get("build") or {}
    print(f"building with {json.dumps(b)}" + (f", against {m.spec['reference']}" if m.spec.get("reference") else ""), flush=True)
    m.exact_mass(log=print)
    r = export(m, b.get("engine", "auto"), b.get("runner", "none"), float(b.get("chord", 0.1)), b.get("collision", "parts"), log=print,
               colors=b.get("colors", True), studio=a.studio or None, actuator=b.get("actuator", "position"), control=b.get("control", "position"),
               detail=b.get("detail", "normal"), reference=m.spec.get("reference"))
    v = r["validation"]
    print(f"URDF {r['urdf']} · {r['mass_kg']} kg · checks {'passed' if v['ok'] else 'FAILED'}"
          + "".join(f"\n  {f['level']}: {f['title']}" for f in r.get("review") or [] if f["level"] != "info"))
    return 0 if v["ok"] else 1


def main(argv=None) -> int:
    import sys

    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] == "build":
        return build(args[1:])
    ap = argparse.ArgumentParser(prog="model-crafter", description=__doc__.split("\n")[0])
    ap.add_argument("step", help="the STEP assembly (.step, .stp)")
    ap.add_argument("--out", help="the output folder (default: ./<file>_robot)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8300)
    ap.add_argument("--spec", help="start from this robot definition (robot.json, or robot-studio's cad_robot.json) when DIR has none")
    ap.add_argument("--allowed-hosts", default="", help="names the page may also be reached by (a reverse proxy, a tunnel), comma separated")
    a = ap.parse_args(args)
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
