"""A crude mesh reduction on a grid (copied from robot-studio's worldstudio/model_source.py)."""
from __future__ import annotations

import numpy as np

MAX_TRIS = 60000  # a part's display and solver mesh: print files of 100 000 to 700 000 triangles are reduced to this


def reduce_mesh(v: np.ndarray, f: np.ndarray, max_tris: int = MAX_TRIS) -> tuple[np.ndarray, np.ndarray]:
    """A mesh of far more triangles than a strength study can use, clustered on a grid that is made finer until it is under
    `max_tris` triangles at its coarsest: a crude reduction that keeps the shape (flat faces stay flat, a thin wall stays
    as long as it is thicker than a cell)."""
    if len(f) <= max_tris:
        return v, f
    import trimesh

    ext = float(np.max(v.max(0) - v.min(0)))
    made = []
    for cells in (60, 90, 130, 190, 280, 400):
        step = ext / cells
        q = np.round((v - v.min(0)) / step).astype(np.int64)
        key = q[:, 0] * 1000003 + q[:, 1] * 1009 + q[:, 2]
        uk, inv = np.unique(key, return_inverse=True)
        cen = np.zeros((len(uk), 3))
        np.add.at(cen, inv, v)
        cen /= np.bincount(inv)[:, None]
        ff = inv[f]
        ok = (ff[:, 0] != ff[:, 1]) & (ff[:, 1] != ff[:, 2]) & (ff[:, 0] != ff[:, 2])
        m = trimesh.Trimesh(cen, ff[ok], process=True)
        m.remove_unreferenced_vertices()
        if len(m.faces) > max_tris and made:
            break
        made.append((np.asarray(m.vertices), np.asarray(m.faces)))
        if len(m.faces) > max_tris:
            break
    ok_ = [x for x in made if len(x[1]) <= max_tris]
    return ok_[-1] if ok_ else made[0]


