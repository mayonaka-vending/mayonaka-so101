"""Fetch only upstream public inputs. Replay itself never downloads anything."""
import argparse
import hashlib
import json
from pathlib import Path
import tempfile
import time
import urllib.request
import zipfile

HERE = Path(__file__).resolve().parent
DEFAULT = HERE.parent / "build-inputs"
LOCK = json.loads((HERE / "inputs.json").read_text())


def valid(path, entry):
    if path.is_symlink() or not path.is_file() or path.stat().st_size != entry["size"]:
        return False
    return hashlib.sha256(path.read_bytes()).hexdigest() == entry["sha256"]


def verify(cache):
    for name, entry in LOCK.items():
        if not valid(cache / name, entry):
            raise ValueError(f"Missing or changed {name}. Run python3 matrix/fetch.py with this cache.")


def fetch(cache):
    for name, entry in LOCK.items():
        target = cache / name
        if valid(target, entry):
            continue
        if target.exists() or target.is_symlink():
            raise ValueError(f"Unexpected existing file {name}. Use a fresh input directory.")
        target.parent.mkdir(parents=True, exist_ok=True)
        print("Fetching", name, flush=True)
        for attempt in range(3):
            try:
                with urllib.request.urlopen(entry["url"], timeout=60) as response:
                    data = response.read(entry["size"] + 1)
                break
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(2 ** attempt)
        if len(data) != entry["size"] or hashlib.sha256(data).hexdigest() != entry["sha256"]:
            raise ValueError(f"Upstream bytes do not match lock for {name}")
        with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as f:
            f.write(data)
        Path(f.name).replace(target)
    verify(cache)


def unpack(cache, dest):
    """Read verified native libraries, headers and notices. No package installation."""
    verify(cache)
    dest.mkdir(parents=True, exist_ok=False)
    for name in LOCK:
        if not name.endswith(".whl"):
            continue
        with zipfile.ZipFile(cache / name) as wheel:
            for path in wheel.namelist():
                if path.endswith("/") or not (
                    path.startswith(("mujoco/include/", "numpy/_core/include/",
                                     "numpy.libs/", "mujoco_core.libs/"))
                    or path in ("mujoco/libmujoco.so.4.2.0", "numpy/random/lib/libnpyrandom.a")
                    or ".dist-info/licenses/" in path
                ):
                    continue
                output = dest / path
                if not output.resolve().is_relative_to(dest.resolve()):
                    raise ValueError("Invalid wheel member")
                output.parent.mkdir(parents=True, exist_ok=True)
                output.write_bytes(wheel.read(path))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=DEFAULT)
    parser.add_argument("--check", action="store_true", help="check an existing cache offline")
    args = parser.parse_args()
    (verify if args.check else fetch)(args.cache.resolve())
    print(f"Verified {len(LOCK)} inputs in {args.cache}")
