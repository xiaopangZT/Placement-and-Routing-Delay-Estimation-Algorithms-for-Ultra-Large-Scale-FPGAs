#!/usr/bin/env python3
"""Alternate official CLI binaries on empty and full requests, single process.

Usage: python3 tools/benchmark_calibration.py OLD_ESTIMATE NEW_ESTIMATE REQUESTS
       OUTPUT_DIRECTORY
Uses Linux /usr/bin/time for per-child CPU and peak RSS (not cumulative RSS).
"""

import csv
import hashlib
import pathlib
import subprocess
import sys
import tempfile


def main():
    if len(sys.argv) != 5:
        raise SystemExit(__doc__)
    old, new, requests, directory = map(pathlib.Path, sys.argv[1:])
    directory.mkdir(parents=True, exist_ok=True)
    hashes = {}
    with tempfile.TemporaryDirectory(dir=directory) as temporary:
        temporary = pathlib.Path(temporary)
        empty = temporary / "empty.csv"
        empty.write_text("From,To\n")
        with (directory / "cli_timing.csv").open("w", newline="") as report:
            writer = csv.writer(report)
            writer.writerow([
                "round", "model", "mode", "user_s", "system_s", "cpu_s",
                "wall_s", "peak_rss_kib", "sha256",
            ])
            for mode, source in [("startup", empty), ("full", requests)]:
                for round_number in range(5):
                    models = [("legacy", old), ("hierarchical", new)]
                    if round_number % 2:
                        models.reverse()
                    for name, binary in models:
                        output = temporary / "result.csv"
                        stats = temporary / "time.txt"
                        subprocess.run([
                            "/usr/bin/time", "-f", "%U,%S,%e,%M", "-o",
                            str(stats), str(binary.resolve()), "-in",
                            str(source.resolve()), "-out", str(output),
                        ], check=True)
                        user, system, wall, rss = stats.read_text().strip().split(",")
                        digest = hashlib.sha256()
                        with output.open("rb") as result:
                            for chunk in iter(lambda: result.read(1024 * 1024), b""):
                                digest.update(chunk)
                        digest = digest.hexdigest()
                        key = (name, mode)
                        if hashes.setdefault(key, digest) != digest:
                            raise RuntimeError(f"nondeterministic output: {key}")
                        if int(rss) * 1024 >= 2_000_000_000:
                            raise RuntimeError(f"2 GB memory limit exceeded: {key}")
                        writer.writerow([
                            round_number, name, mode, user, system,
                            f"{float(user) + float(system):.2f}", wall, rss, digest,
                        ])
                        report.flush()


if __name__ == "__main__":
    main()
