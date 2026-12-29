"""Fetch what the page's FreeCAD view needs to run FreeCAD on this machine (Linux x86_64, WSL too), its window shown in the page.

    python tools/get_freecad_native.py                 about 785 MB to download, 2.5 GB unpacked; no root needed
    python tools/get_freecad_native.py --from FILE     FreeCAD's AppImage, downloaded before

Into ~/.local/share/model-crafter/native ($FREECAD_NATIVE names another folder; not on a Windows drive: thousands of small files):
    freecad/    FreeCAD 1.1.3's own AppImage, unpacked (https://github.com/FreeCAD/FreeCAD, LGPL-2.1-or-later)
    vnc/        TigerVNC's X server and noVNC, from Ubuntu 24.04's packages (GPL-2, MPL-2.0), unpacked, not installed
The files are pinned: one whose SHA-256 is another is refused.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

VERSION = "1.1.3"
APP = (f"https://github.com/FreeCAD/FreeCAD/releases/download/{VERSION}/FreeCAD_{VERSION}-Linux-x86_64-py311.AppImage",
       "3a853eb69ee595f779f2255dbf80a765926981d8ff68903cefee4dfb03a8f5ef")
DEBS = {   # package -> SHA-256 (apt itself checks Ubuntu's signature too)
    "tigervnc-standalone-server": "a51c4686dc0e95fdc8fb7109ef17a7399267eb70a1a58df2ab2c6f155448584b",
    "tigervnc-common": "69be5ad23b703a8f199e5aa6571f6c2dbb73f131926dd14dd06766b04515589e",
    "x11-xkb-utils": "69df4191e165f8b89d067f6234fcce89a4923d27d1e66dd92e6d63d6da93cdb0",
    "libxfont2": "e2ed49a20ccff6ffa52719a6cd118538e24c434d9035acd7fb736e7e4f8d6485",
    "libfontenc1": "0c5d57211cac9659e7f4c856f5e1922c4a522fe8bcf5776e9707b2811f965702",
    "novnc": "52022b96f5540ffa8d3626279172616b9f395820f50a96924e6089117647d1be"}


def dest() -> Path:
    return Path(os.environ.get("FREECAD_NATIVE") or Path.home() / ".local" / "share" / "model-crafter" / "native")


def check(f: Path, sha: str) -> None:
    with f.open("rb") as r:
        got = hashlib.file_digest(r, "sha256").hexdigest()
    if got != sha:
        raise SystemExit(f"{f.name}: SHA-256 {got} is not the pinned {sha}: refused")


def put(new: Path, at: Path) -> None:
    if at.exists():
        shutil.rmtree(at)
    shutil.move(str(new), str(at))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--from", dest="file", type=Path, help="FreeCAD's AppImage, already downloaded")
    ap.add_argument("--only", choices=("freecad", "vnc"))
    a = ap.parse_args()
    D = dest()
    D.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=D) as tmp:
        t = Path(tmp)
        if a.only != "freecad":
            (t / "debs").mkdir()
            subprocess.run(["apt-get", "download", *DEBS], cwd=t / "debs", check=True, stdout=subprocess.DEVNULL)
            for name, sha in DEBS.items():
                f = next((t / "debs").glob(f"{name}_*.deb"))
                check(f, sha)
                subprocess.run(["dpkg", "-x", str(f), str(t / "vnc")], check=True)
            put(t / "vnc", D / "vnc")
            print(f"VNC: {D / 'vnc'}", flush=True)
        if a.only != "vnc":
            f = a.file.resolve() if a.file else t / "FreeCAD.AppImage"
            if not a.file:
                print(f"downloading {APP[0]} ...", flush=True)
                with urllib.request.urlopen(APP[0], timeout=60) as r, f.open("wb") as o:  # noqa: S310  (a pinned https URL)
                    shutil.copyfileobj(r, o, 1 << 20)
            check(f, APP[1])
            f.chmod(0o755)
            subprocess.run([str(f), "--appimage-extract"], cwd=t, check=True, stdout=subprocess.DEVNULL)
            put(t / "squashfs-root", D / "freecad")
            print(f"FreeCAD {VERSION}: {D / 'freecad'}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
