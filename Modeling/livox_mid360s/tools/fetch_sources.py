"""Download the official Livox files the twin is built from into ../source/ and check their SHA-256.

    python tools/fetch_sources.py            # from Modeling/livox_mid360s/, any Python 3 (stdlib only)

The files are not in git (17 MB CSV, two 5 MB STEPs); everything derived from them is.
"""

from __future__ import annotations

import hashlib
import sys
import urllib.request
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[1] / "source"
CDN = "https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S"
GITHUB = "https://raw.githubusercontent.com/Livox-SDK/livox_laser_simulation/main"

# (local path, URL, SHA-256 of the copy downloaded on 2026-11-28 or None to skip the check)
FILES = [
    # Livox's Mid-360 scan-pattern table (MIT licence), uploaded 2023-03-29
    ("pattern/mid360.csv", f"{GITHUB}/scan_mode/mid360.csv",
     "aa1fc08b6a4400608dbd6ee832b7ea3a9c3c37197e734f60f58fe5abf762269a"),
    ("pattern/LICENSE", f"{GITHUB}/LICENSE", None),
    # Mid-360S downloads page (livoxtech.com/mid-360s/downloads), files dated 2026-04-15
    ("cad/mid-360S.stp", f"{CDN}/Mid-360S%203D%20Model/mid-360S.stp",
     "62eda1dd93160b57269e25162e4119922ac6efe941b27b2f2d727705ac3fe363"),
    ("cad/mid-360s_fov.stp", f"{CDN}/Mid-360S%20FOV%E6%95%B0%E6%A8%A1/mid-360s_fov.stp",
     "bb9c55a2bcdb91a3db78b1f9f667ed347056395c75f85f46f5c89cff4ec2f409"),
]


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    bad = 0
    for rel, url, digest in FILES:
        path = SOURCE / rel
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            print(f"downloading {rel}")
            urllib.request.urlretrieve(url, path)
        if digest and sha256(path) != digest:
            print(f"  {rel}: SHA-256 differs from the copy the twin was built from. Livox may have updated it;"
                  " rebuild and re-check the twin before trusting it.")
            bad += 1
        else:
            print(f"  {rel}: ok")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
