# AprilTag detector sources

This directory contains the AprilTag 3.1 C detector and `tagCustom48h12` family used by AprilVINS. The upstream project is [AprilRobotics/apriltag](https://github.com/AprilRobotics/apriltag).

The C sources and headers are retained from the detector used in the existing AprilVINS pipeline. Only the required family and common detector code are included; other tag families, Python extension code, and demonstration programs are omitted. `SOURCE_SHA256.json` records the included upstream files. The CMake file is provided by this project to build the standalone shared library.

The detector sources are licensed under the [BSD 2-Clause license](LICENSE.md), with their original copyright notices preserved. The project-provided CMake file follows the root GPL v3 license.
