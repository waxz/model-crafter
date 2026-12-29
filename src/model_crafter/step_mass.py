"""Exact mass properties of a scan's parts, from the STEP's solids (OpenCascade BRepGProp), at unit density.

    python -m model_crafter.step_mass STEP PARTS_JSON OUT_JSON

OUT_JSON: {"parts": {part id: {"vol_mm3", "com_mm": [3], "I_mm5": [[3x3]]}}, "seconds": s}: the volume, the centre of mass and the
inertia about it (world axes, the assembly as built), for a density of 1: times the material's density (kg/mm^3 ...) they are the
part's mass and inertia. The scan (step_parts.scan_ocp) writes the same numbers into parts.json for a file read now; this is for a
scan made before it did. Parts are found by their placement (the label path the scan keeps).
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path


def props(shape) -> dict:
    """{vol_mm3, com_mm, I_mm5} of a placed shape (an inside-out solid's negative volume turned round)."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    m = g.Mass()
    c = g.CentreOfMass()
    M = g.MatrixOfInertia()   # (about the centre of mass, the world's axes)
    s = -1.0 if m < 0 else 1.0
    return {"vol_mm3": abs(m), "com_mm": [c.X(), c.Y(), c.Z()],
            "I_mm5": [[s * M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]}


def read(step: str, parts: list) -> dict:
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    from model_crafter.assembly_edit import _doc
    from model_crafter.step_parts import xcaf_leaves

    t0 = time.time()
    doc, _ = _doc(step)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    by_path = {tuple(chain): sh for _, _, sh, chain in xcaf_leaves(st)}
    out = {}
    for p in parts:
        sh = by_path.get(tuple(p.get("path") or ()))
        if sh is not None:
            out[int(p["id"])] = props(sh)
    return {"parts": out, "seconds": round(time.time() - t0, 1)}


def main(argv=None) -> int:
    a = argv if argv is not None else sys.argv[1:]
    if len(a) != 3:
        print(__doc__)
        return 2
    parts = json.loads(Path(a[1]).read_text())["parts"]
    res = read(a[0], parts)
    from model_crafter.step_parts import write_atomic

    write_atomic(Path(a[2]), json.dumps(res))
    print(f"RESULT {json.dumps({'parts': len(res['parts']), 'of': len(parts), 'seconds': res['seconds']})}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
