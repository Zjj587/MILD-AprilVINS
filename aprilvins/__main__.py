# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Run with python -m aprilvins from the repository root."""
import argparse
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(
        description="Run offline AprilVINS on a prepared X5 sensor package"
    )
    parser.add_argument(
        "--input", required=True, type=Path, help="Directory containing input.json and sensors.bag"
    )
    parser.add_argument(
        "--output", required=True, type=Path, help="New result directory (must not exist)"
    )
    parser.add_argument(
        "--apriltag-library",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "build/apriltag/libapriltag.so",
    )
    parser.add_argument(
        "--threads", type=int, default=4, help="AprilTag detector threads (default: 4)"
    )
    args = parser.parse_args()
    # Set these before importing NumPy/SciPy to avoid BLAS oversubscription.
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    os.environ["OMP_NUM_THREADS"] = "1"
    try:
        from .pipeline import run

        run(args.input, args.output, args.apriltag_library, args.threads)
    except KeyboardInterrupt:
        parser.exit(130, "AprilVINS interrupted. Choose a new output directory to run again.\n")
    except ImportError as error:
        parser.exit(1, f"Missing dependency: {error}. Install aprilvins/requirements.txt.\n")
    except Exception as error:
        parser.exit(1, f"AprilVINS failed: {error}\n")


if __name__ == "__main__":
    main()
