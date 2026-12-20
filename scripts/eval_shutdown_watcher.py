#!/usr/bin/env python3
"""Wait for a new race evaluation report, then exit so launch can shut down."""

import argparse
import json
import os
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report-file", required=True)
    parser.add_argument("--poll", type=float, default=0.2)
    args = parser.parse_args()

    start_ns = time.time_ns()
    poll = max(0.02, args.poll)
    while True:
        try:
            stat = os.stat(args.report_file)
            if stat.st_mtime_ns >= start_ns:
                with open(args.report_file, encoding="utf-8") as stream:
                    json.load(stream)
                print(
                    f"Evaluation report written: {args.report_file}; "
                    "shutting down launch.",
                    flush=True,
                )
                return 0
        except (FileNotFoundError, OSError, ValueError):
            pass
        time.sleep(poll)


if __name__ == "__main__":
    raise SystemExit(main())
