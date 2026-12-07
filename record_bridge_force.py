#!/usr/bin/env python3
"""Record half bridge, full bridge, and external force in a single run."""

from bowcal.calibration import main as calibrate


def main(argv=None) -> int:
    return calibrate(argv, single_position=True)


if __name__ == "__main__":
    raise SystemExit(main())
