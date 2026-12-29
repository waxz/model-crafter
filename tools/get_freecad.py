"""Fetch FreeCAD for the browser (https://github.com/Virtastic/freecad-web, LGPL-2.1-or-later) into vendor/freecad-web.

    python tools/get_freecad.py                 about 443 MB to download, 780 MB unpacked
    python tools/get_freecad.py --from FILE     the release's file, downloaded before

The release file is pinned: a file whose SHA-256 is not the one below is refused and nothing is unpacked. The page's FreeCAD view
uses parts of freecad-web that its project does not promise to keep (web/freecad_bridge.js), so try the view before you change the
version. $FREECAD_WEB names another folder.
"""
from __future__ import annotations

import argparse
import hashlib
import shutil
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

VERSION = "1.0.10"
ASSET = f"freecad-web-v{VERSION}-webroot.tar.gz"
URL = f"https://github.com/Virtastic/freecad-web/releases/download/v{VERSION}/{ASSET}"
SHA = "c52e583bff5d891a18a02efde7f298882a7818518a19f89fdd353677330d34f6"
DEST = Path(__file__).resolve().parents[1] / "vendor" / "freecad-web"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--from", dest="file", type=Path, help="the release file, already downloaded")
    a = ap.parse_args()
    DEST.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=DEST.parent) as tmp:
        f = a.file or Path(tmp) / ASSET
        if not a.file:
            print(f"downloading {URL} ...")
            with urllib.request.urlopen(URL, timeout=60) as r, f.open("wb") as o:  # noqa: S310  (a pinned https URL)
                shutil.copyfileobj(r, o, 1 << 20)
        with f.open("rb") as r:
            sha = hashlib.file_digest(r, "sha256").hexdigest()
        if sha != SHA:
            print(f"{f.name}: SHA-256 {sha} is not the pinned {SHA}: refusing", file=sys.stderr)
            return 1
        out = Path(tmp) / "x"
        with tarfile.open(f) as t:
            t.extractall(out, filter="data")
        top = out / "html"
        if not (top / "freecad-gui.html").is_file():
            print(f"no freecad-gui.html in {f.name}: refusing", file=sys.stderr)
            return 1
        if DEST.is_symlink() or DEST.is_file():
            DEST.unlink()
        elif DEST.exists():
            shutil.rmtree(DEST)
        shutil.move(str(top), str(DEST))
    print(f"FreeCAD for the browser {VERSION}: {DEST}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
