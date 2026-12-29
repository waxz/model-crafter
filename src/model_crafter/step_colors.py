"""The colours a STEP gives its parts and their faces (OpenCascade XCAF), for the parts of a scan.

    python -m model_crafter.step_colors STEP PARTS_JSON OUT_JSON

PARTS_JSON is the scan's parts.json (each part's placement path, step_parts.xcaf_leaves); OUT_JSON gets
    {"parts": {part id: {"hex": "#rrggbb" | null, "faces": {face index: "#rrggbb"}}}, "seconds": s}
A part's colour: its placement's (the instance's, from the deepest component up), else its shape's. A face's: the colour set on that
face of the part's shape, when there is one and it differs from the part's. The face index is the face's place in the part's faces
as OpenCascade lists them (TopExp_Explorer), which is how the scan numbers them in its meshes (s{id}: a face index a triangle).
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path


def read(step: str, parts: list) -> dict:
    from model_crafter.assembly_edit import _doc

    t0 = time.time()
    doc, st = _doc(step)
    return {"parts": read_doc(doc, st, parts), "seconds": round(time.time() - t0, 1)}


def read_doc(doc, st, parts: list) -> dict:
    """Of an open file (assembly_edit._doc)."""
    from OCP.Quantity import Quantity_Color
    from OCP.TCollection import TCollection_AsciiString
    from OCP.TDF import TDF_Label, TDF_Tool
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.XCAFDoc import XCAFDoc_ColorTool, XCAFDoc_ColorType, XCAFDoc_DocumentTool

    from model_crafter.step_parts import label_entry

    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    data = doc.Main().Data()
    kinds = (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen)

    def label(entry: str):
        lab = TDF_Label()
        TDF_Tool.Label_s(data, TCollection_AsciiString(entry), lab, False)
        return lab

    def colour_of(obj) -> str | None:
        """A label's colour (the static lookup) or a shape's (the tool's)."""
        c = Quantity_Color()
        get = XCAFDoc_ColorTool.GetColor_s if isinstance(obj, TDF_Label) else ct.GetColor
        for k in kinds:
            if get(obj, k, c):
                return "#" + Quantity_Color.ColorToHex_s(c, False).ToCString().lower().lstrip("#")   # (sRGB, as the file has it)
        return None

    def of_faces(lab) -> list:   # [each face's colour] of a definition (looked up once, however often the part is placed)
        e = label_entry(lab)
        if e not in seen:
            ex, seen[e] = TopExp_Explorer(st.GetShape_s(lab), TopAbs_FACE), []
            while ex.More():
                seen[e].append(colour_of(ex.Current()))
                ex.Next()
        return seen[e]

    out, seen = {}, {}
    for p in parts:
        chain = p.get("path") or []
        if not chain:
            continue
        labs = [label(e) for e in chain]
        shape_lab = labs[-1]
        if len(labs) > 1:
            ref = TDF_Label()
            if st.GetReferredShape_s(labs[-1], ref):
                shape_lab = ref
        hexes = None
        for lab in reversed(labs[1:]):   # the placements, deepest first
            hexes = colour_of(lab)
            if hexes:
                break
        if not hexes:
            hexes = colour_of(shape_lab) or colour_of(st.GetShape_s(shape_lab))
        faces = {k: h for k, h in enumerate(of_faces(shape_lab)) if h and h != hexes}
        if hexes is None and faces:   # (only its faces coloured: the most common one is the part's)
            vals = list(faces.values())
            hexes = max(set(vals), key=vals.count)
            faces = {k: v for k, v in faces.items() if v != hexes}
        out[int(p["id"])] = {"hex": hexes, "faces": faces}
    return out


def main(argv=None) -> int:
    a = argv if argv is not None else sys.argv[1:]
    if len(a) != 3:
        print(__doc__)
        return 2
    parts = json.loads(Path(a[1]).read_text())["parts"]
    res = read(a[0], parts)
    from model_crafter.step_parts import write_atomic

    write_atomic(Path(a[2]), json.dumps(res))
    n = sum(1 for v in res["parts"].values() if v["hex"])
    nf = sum(len(v["faces"]) for v in res["parts"].values())
    print(f"RESULT {json.dumps({'parts': n, 'faces': nf, 'seconds': res['seconds']})}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
