"""model-crafter FILE.step [--out DIR] [--port 8300]: a STEP assembly's parts in the browser, made into a robot (URDF).
   model-crafter build FILE.step --spec robot.json --out DIR: the URDF made again, the same way, without the page.
   model-crafter asset FILE.step --out DIR [--name N] [--to LIBRARY]: an asset of robotnode's world (asset.py).
   Both use the builders' options kept in the robot's definition, as the page's dialogs do.

The parts are read and meshed once (DIR/cache), the robot's definition is DIR/robot.json (saved as it is edited), the export writes
DIR/robot/ (URDF, meshes, a robotnode config) and DIR/project.yaml (robot-studio opens DIR). DIR: ./<file>_robot by default.
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path


def build(argv) -> int:
    """model-crafter build STEP --spec robot.json --out DIR: the URDF made again without the page, with the builder's options the
    robot's file keeps (its "build": engine, detail, collision, simulator, drives, controller; its reference URDF compared). --studio alone: the studio project it keeps, too."""
    ap = argparse.ArgumentParser(prog="model-crafter build", description=build.__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("--spec", help="robot.json (default: the output folder's, else the builder config found for the STEP; or a robot folder's <name>.model-crafter.json, or robot-studio's cad_robot.json)")
    ap.add_argument("--reference", help="make it the robot of this URDF (the vendor's): its links, joints, frames, limits and inertias, the STEP's parts its shapes")
    ap.add_argument("--out", required=True, help="the output folder (its cache is made once)")
    ap.add_argument("--studio", nargs="?", const="", metavar="FOLDER", help="also write it as a project of a robot-studio workspace, in this folder (none given: the one the robot's file "
                                                                              "keeps); one given is kept there")
    ap.add_argument("--workspace", help="that workspace, a folder of projects (default: the one the robot's file keeps, else $STUDIO_EXAMPLES, robot-studio's examples)")
    a = ap.parse_args(argv)
    import json
    import shutil

    from model_crafter.export import export
    from model_crafter.model import Model

    m = Model(Path(a.step).expanduser(), Path(a.out).expanduser())
    m.out.mkdir(parents=True, exist_ok=True)
    if a.spec and Path(a.spec).expanduser().resolve() != m.spec_file.resolve():
        shutil.copy2(Path(a.spec).expanduser(), m.spec_file)
    m.load(log=print)
    if a.reference:
        from model_crafter.reference import from_reference, need_ref

        m.spec, _ = from_reference(m, need_ref(a.reference), log=print)
        m.spec["reference"] = a.reference
        m.save_spec()
    elif not m.spec_file.is_file():
        raise SystemExit("no builder config for this STEP: --spec robot.json, or --reference its URDF")
    b = m.spec["build"] = dict(m.spec.get("build") or {})
    folder = None
    if a.studio is not None:   # (written only when asked: the folder kept may be a project of somebody else's machine)
        if a.studio:
            b["studio"] = a.studio
        if a.workspace:
            b["workspace"] = str(Path(a.workspace).expanduser().resolve()) if not a.workspace.startswith("$") else a.workspace
        folder = b.get("studio")
        if not folder:
            raise SystemExit("--studio: the robot's file keeps no studio project; name one: --studio FOLDER")
        m.save_spec()
    elif a.workspace:
        raise SystemExit("--workspace goes with --studio")
    print(f"building with {json.dumps(b)}" + (f", against {m.spec['reference']}" if m.spec.get("reference") else ""), flush=True)
    m.exact_mass(log=print)
    r = export(m, b.get("engine", "auto"), b.get("runner", "none"), float(b.get("chord", 0.1)), b.get("collision", "parts"), log=print,
               colors=b.get("colors", True), studio=folder, workspace=b.get("workspace"), actuator=b.get("actuator", "position"), control=b.get("control", "position"),
               detail=b.get("detail", "normal"), reference=m.spec.get("reference"))
    for c in r.get("corrected") or []:
        print(f"  {c['link']}: {c['parts_kg']:.4f} kg of parts {c['correction_kg']:+.4f} kg correction = {c['total_kg']:.4f} kg")
    for w in r.get("weighed") or []:
        print(f"  {w['link']}: its parts weigh {w['mass_pct']:+.1f} % of the mass given, centre {w['com_mm']:.1f} mm off, inertia {', '.join(f'{x:+.0f}' for x in w['inertia_pct'])} %")
    v = r["validation"]
    same = (r.get("compare") or {}).get("same")
    if same:
        print("the reference's robot: " + ("the same" if same["same"] else "not the same: " + "; ".join(same["diffs"][:8])) + f" (largest differences: {json.dumps(same['worst'])})")
    print(f"URDF {r['urdf']} · {r['mass_kg']} kg · checks {'passed' if v['ok'] else 'FAILED'}"
          + (f"\nstudio project {r['studio']['path']}" if r.get("studio") else f"\n(its studio project, {b['studio']}, is written with --studio)" if b.get("studio") else "")
          + "".join(f"\n  {f['level']}: {f['title']}" for f in r.get("review") or [] if f["level"] != "info"))
    return 0 if v["ok"] else 1


def main(argv=None) -> int:
    import sys

    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] == "build":
        return build(args[1:])
    if args and args[0] == "asset":
        from model_crafter.asset import main as asset

        return asset(args[1:])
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
    print(f"model-crafter: {c.ui.url}{'/?key=' + c.ui.key if c.ui.key else ''}  ({step.name} -> {out})", flush=True)
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        c.ui.stop()
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
