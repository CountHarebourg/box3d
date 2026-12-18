#!/usr/bin/env python3
"""Create the single replaceable Box3D experiment-results archive."""
from __future__ import annotations

import os
from pathlib import Path
import sys
import zipfile


def main() -> int:
    if len(sys.argv) != 3:
        print("usage: package_results.py RESULTS_DIRECTORY OUTPUT_ZIP", file=sys.stderr)
        return 2

    source = Path(sys.argv[1]).resolve()
    destination = Path(sys.argv[2]).resolve()
    temporary = Path(str(destination) + ".tmp")

    if not source.is_dir():
        raise FileNotFoundError(f"results directory does not exist: {source}")

    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary.unlink(missing_ok=True)

    try:
        entries = 0
        with zipfile.ZipFile(temporary, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
            for root, directories, files in os.walk(source):
                directories.sort()
                files.sort()
                for filename in files:
                    path = Path(root) / filename
                    archive_name = path.relative_to(source).as_posix()
                    archive.write(path, archive_name)
                    entries += 1

        if entries == 0:
            raise RuntimeError("refusing to create an empty results archive")

        if not zipfile.is_zipfile(temporary):
            raise RuntimeError("temporary output is not a valid ZIP archive")

        with zipfile.ZipFile(temporary, "r") as archive:
            bad_entry = archive.testzip()
            if bad_entry is not None:
                raise RuntimeError(f"ZIP CRC validation failed for: {bad_entry}")
            if len(archive.namelist()) != entries:
                raise RuntimeError("ZIP entry count does not match packaged file count")

        os.replace(temporary, destination)
        size = destination.stat().st_size
        if size <= 0:
            raise RuntimeError("final ZIP is empty")

        print(f"ZIP_CREATED={destination}")
        print(f"ZIP_FILES={entries}")
        print(f"ZIP_BYTES={size}")
        return 0
    except Exception:
        temporary.unlink(missing_ok=True)
        raise


if __name__ == "__main__":
    raise SystemExit(main())
