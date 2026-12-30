#!/usr/bin/env python3
"""fetch_sitl.py - download the pinned ArduCopter SITL binary and its defaults.

The files go to <install_dir>/<tag>/ (by default ../ardupilot-sitl/ next to the
repository), never into a repository. Each file must match the SHA-256 pinned
in config.py; a file that does not match is removed and the script fails, so
a moved tag or a corrupted download cannot silently change the simulator.

Usage:
  fetch_sitl.py [--dir DIR]
Prints the directory with `arducopter` and `copter.parm` on success.
"""

import argparse
import hashlib
import os
import sys
import urllib.request
from pathlib import Path

from config import CONFIG


class FetchError(RuntimeError):
    pass


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def fetch(url, dest, expected_sha256):
    if dest.exists() and sha256(dest) == expected_sha256:
        return
    tmp = dest.with_name(dest.name + ".part")
    print(f"downloading {url}", file=sys.stderr)
    with urllib.request.urlopen(url, timeout=60) as resp, open(tmp, "wb") as out:
        while chunk := resp.read(1 << 20):
            out.write(chunk)
    actual = sha256(tmp)
    if actual != expected_sha256:
        tmp.unlink()
        raise FetchError(
            f"SHA-256 mismatch for {url}\n  expected {expected_sha256}\n  got      {actual}\n"
            "Was the release replaced? Check it before updating config.py."
        )
    os.replace(tmp, dest)


def ensure_sitl(install_dir=None):
    """Returns (binary, defaults) paths, downloading what is missing."""
    pin = CONFIG.ardupilot
    target = Path(install_dir or CONFIG.sitl.install_dir) / pin.tag
    target.mkdir(parents=True, exist_ok=True)
    binary, defaults = target / "arducopter", target / "copter.parm"
    fetch(pin.binary_url, binary, pin.binary_sha256)
    fetch(pin.defaults_url, defaults, pin.defaults_sha256)
    binary.chmod(0o755)
    return binary, defaults


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dir", help=f"install directory (default {CONFIG.sitl.install_dir})")
    args = ap.parse_args()
    try:
        binary, _ = ensure_sitl(args.dir)
    except (OSError, FetchError) as e:  # URLError is an OSError
        sys.exit(f"cannot prepare SITL: {e}")
    print(binary.parent)


if __name__ == "__main__":
    main()
