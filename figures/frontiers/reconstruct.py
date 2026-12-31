"""Regenerate Figure 10 and its statistics from the published candidate ledger."""
import argparse
import gzip
import hashlib
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "fullbudget"))
from plot import run

SHA256 = "9d21d534d43c52d319f0ee9a7ca6cddd3f4aac0b243003243c3421317de37a1b"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    opt = parser.add_mutually_exclusive_group()
    opt.add_argument("--plot", action="store_true", help="draw the figure (default)")
    opt.add_argument("--tables-only", action="store_true", help="skip Matplotlib")
    args = parser.parse_args()
    archive = HERE / "candidates.csv.gz"
    with gzip.open(archive, "rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != SHA256:
            raise ValueError("Figure 10 candidate ledger failed its SHA-256 check")
    groups = run(archive, args.output, final=True, plot=not args.tables_only)
    expected = {"all": (2580, 54150, 2158, 1686, 1311, 1201),
                "G": (1440, 49380, 1349, 1083, 869, 781),
                "S": (1140, 4770, 809, 603, 442, 420)}
    keys = "runs scores with_score multiple improved last_worse".split()
    for name, counts in expected.items():
        if tuple(groups[name][k] for k in keys) != counts:
            raise ValueError(f"Figure 10 counts disagree for {name}")
    print("Verified 1,311 calls with improvement and 1,201 of 1,686 with a higher last score.")


if __name__ == "__main__":
    main()
