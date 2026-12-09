"""Freeze complete pose and trace records from a running K1 session."""

import argparse
from pathlib import Path
import tempfile


def snapshot(run):
    # Read downstream files first so references have already been written upstream.
    names = ("sim.jsonl", "publish.jsonl", "recording.jsonl")
    sources = [run / name for name in names]
    if not all(path.is_file() for path in sources):
        raise ValueError("expected a live run with simulation, publisher and pose JSONL")
    destination = Path(tempfile.mkdtemp(prefix="k1-pose-regression-", dir=run.parent))
    for source in sources:
        with source.open("rb") as stream, (destination / source.name).open("xb") as copy:
            remaining = source.stat().st_size
            while remaining:
                line = stream.readline(remaining)
                if not line.endswith(b"\n"):
                    break
                copy.write(line)
                remaining -= len(line)
    return destination


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    try:
        print(snapshot(args.run))
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
