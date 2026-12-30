"""Score a campaign containing native/ and receipts/ under one directory."""
import argparse
from pathlib import Path
from fresh_batch import run as assess_campaign


def run(folder, partial=False):
    folder = Path(folder).resolve()
    return assess_campaign(folder/"native", folder/"receipts", folder/"evaluated", partial)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--partial", action="store_true", help="Checkpoint a subset, without rankings or losses")
    args = parser.parse_args()
    print(run(args.folder, args.partial))
