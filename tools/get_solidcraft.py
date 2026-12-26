"""Fetch SolidCraft (https://github.com/tangency-labs/solidcraft, MIT or Apache-2.0) into vendor/.

    python tools/get_solidcraft.py            both
    python tools/get_solidcraft.py --cli      its command line (vendor/solidcraft-cli, Linux x86_64, about 180 MB): the export's exact engine
    python tools/get_solidcraft.py --web      its web editor (vendor/solidcraft-web, about 120 MB, 295 MB unpacked): "Edit in SolidCraft"

Each release file is pinned: its SHA-256 is the release's SHA256SUMS.txt entry; a download that does not match is refused and
nothing is unpacked. $SOLIDCRAFT_CLI and $SOLIDCRAFT_WEB name others.
"""
from __future__ import annotations

import argparse
import hashlib
import shutil
import sys
import tarfile
import tempfile
import urllib.request
import zipfile
from pathlib import Path

VERSION = "0.73.0"
BASE = f"https://github.com/tangency-labs/solidcraft/releases/download/v{VERSION}/"
FILES = {"cli": (f"solidcraft-cli-{VERSION}-linux-x86_64.tar.gz", "7ac0b38256450bc4579180b43885e1dad7d8a4d64adb0f0e459bbb84c2e9e168", "solidcraft-cli"),
         "web": (f"solidcraft-web-{VERSION}.zip", "0d9853467c3f16f20612f08e1ddc1b755e3f093844bbf1ca2070758c068dede4", "solidcraft-web")}
VENDOR = Path(__file__).resolve().parents[1] / "vendor"


def fetch(kind: str) -> int:
    asset, sha, folder = FILES[kind]
    dest = VENDOR / folder
    VENDOR.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=VENDOR) as tmp:
        f = Path(tmp) / asset
        print(f"downloading {BASE + asset} ...")
        with urllib.request.urlopen(BASE + asset, timeout=60) as r, f.open("wb") as o:  # noqa: S310  (a pinned https URL)
            shutil.copyfileobj(r, o, 1 << 20)
        h = hashlib.sha256(f.read_bytes()).hexdigest()
        if h != sha:
            print(f"{asset}: SHA-256 {h} is not the pinned {sha}: refusing", file=sys.stderr)
            return 1
        out = Path(tmp) / "x"
        if kind == "cli":
            with tarfile.open(f) as t:
                t.extractall(out, filter="data")
        else:
            with zipfile.ZipFile(f) as z:
                for info in z.infolist():
                    target = (out / info.filename).resolve()
                    if out.resolve() not in target.parents and target != out.resolve():
                        print(f"unsafe path in the zip: {info.filename}: refusing", file=sys.stderr)
                        return 1
                z.extractall(out)
        tops = list(out.iterdir())
        top = tops[0] if len(tops) == 1 and tops[0].is_dir() else out
        need = top / ("solidcraft-cli" if kind == "cli" else "index.html")
        if not need.is_file():
            print(f"no {need.name} in {asset}: refusing", file=sys.stderr)
            return 1
        if dest.is_symlink() or dest.is_file():
            dest.unlink()
        elif dest.exists():
            shutil.rmtree(dest)
        shutil.move(str(top), str(dest))
    print(f"SolidCraft {VERSION} {kind}: {dest}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--cli", action="store_true")
    ap.add_argument("--web", action="store_true")
    a = ap.parse_args()
    kinds = [k for k in ("cli", "web") if getattr(a, k)] or ["cli", "web"]
    return max(fetch(k) for k in kinds)


if __name__ == "__main__":
    sys.exit(main())
