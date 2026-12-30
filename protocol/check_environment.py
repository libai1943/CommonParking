"""Check the exact runtime packages before compiling or launching planners."""
from importlib.metadata import version, PackageNotFoundError
from pathlib import Path
import sys
base = Path(__file__).resolve().parent
pins = []
for p in (base / "requirements.txt", base.parent / "scoring" / "requirements.txt"):
    pins.extend(s.split("==") for s in p.read_text().splitlines() if "==" in s)
if sys.argv[1] == "1":
    pins.append(("ziglang", "0.13.0"))
try:
    sys.exit(0 if all(version(k) == v for k, v in pins) else 1)
except PackageNotFoundError:
    sys.exit(1)
