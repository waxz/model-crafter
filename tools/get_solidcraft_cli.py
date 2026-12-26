"""Fetch SolidCraft's command line (https://github.com/tangency-labs/solidcraft, MIT or Apache-2.0) into vendor/solidcraft-cli.

    python tools/get_solidcraft_cli.py      the pinned release for Linux x86_64 (about 180 MB), checked, unpacked

The release is pinned: its SHA-256 is the release's SHA256SUMS.txt entry; a download that does not match is refused and nothing is
unpacked. model-crafter's export uses it when it is there (engine auto), else its own engine. $SOLIDCRAFT_CLI names another.
"""
from __future__ import annotations

import hashlib
import shutil
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

VERSION = "0.73.0"
ASSET = f"solidcraft-cli-{VERSION}-linux-x86_64.tar.gz"
SHA256 = "7ac0b38256450bc4579180b43885e1dad7d8a4d64adb0f0e459bbb84c2e9e168"
URL = f"https://github.com/tangency-labs/solidcraft/releases/download/v{VERSION}/{ASSET}"


def main() -> int:
    dest = Path(__file__).resolve().parents[1] / "vendor" / "solidcraft-cli"
    with tempfile.TemporaryDirectory(dir=dest.parent.parent) as tmp:
        f = Path(tmp) / ASSET
        print(f"downloading {URL} ...")
        with urllib.request.urlopen(URL, timeout=60) as r, f.open("wb") as o:  # noqa: S310  (a pinned https URL)
            shutil.copyfileobj(r, o, 1 << 20)
        h = hashlib.sha256(f.read_bytes()).hexdigest()
        if h != SHA256:
            print(f"SHA-256 {h} is not the pinned {SHA256}: refusing", file=sys.stderr)
            return 1
        out = Path(tmp) / "x"
        with tarfile.open(f) as t:
            t.extractall(out, filter="data")
        top = next(out.iterdir())
        if not (top / "solidcraft-cli").is_file():
            print("no solidcraft-cli in the archive: refusing", file=sys.stderr)
            return 1
        if dest.exists():
            shutil.rmtree(dest)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(top), str(dest))
    print(f"SolidCraft {VERSION} command line: {dest / 'solidcraft-cli'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
