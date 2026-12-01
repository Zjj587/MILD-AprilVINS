# Towards Accurate End-Effector Localization for UMI-Style Robotic Manipulation Teaching

<p align="center">
  <a href="https://arxiv.org/abs/2610.09857"><img src="https://img.shields.io/badge/arXiv-2610.09857-b31b1b.svg" alt="Paper on arXiv"></a>
  <a href="https://mild-web.github.io/"><img src="https://img.shields.io/badge/Project-Website-2563eb.svg" alt="Project website"></a>
  <a href="https://mild-web.github.io/assets/videos/supplementary/icra_supplementary_video_v8.mp4"><img src="https://img.shields.io/badge/Demo-Video-8b5cf6.svg" alt="Supplementary video"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPL--3.0-64748b.svg" alt="Code license: GPL v3"></a>
</p>

Official toolkit for AprilTag-assisted visual-inertial localization, with
Insta360 X5 capture, calibration, tag printing, and trajectory export.

## Release status

Checked items are publicly available.

- [x] Paper and project website.
- [x] Supplementary video and trajectory comparisons.
- [x] AprilTag printing tool on the project website.
- [x] Public repository with a GPLv3 license.
- [ ] AprilVINS source code and installation instructions.
- [ ] X5 capture, calibration, and preprocessing tools.
- [ ] Minimal runnable example with TUM trajectory export.
- [ ] MILD dataset and evaluation scripts.

## Intended workflow

1. Print AprilTags and verify their physical dimensions.
2. Calibrate the cameras and IMU, including extrinsics and time alignment.
3. Record synchronized Insta360 X5 camera and IMU data.
4. Prepare and validate the recording.
5. Run AprilVINS.
6. Export a TUM trajectory and inspect it in a trajectory viewer.

Two entry points are planned: a small example that can run without capture
hardware, and a guide for processing a user's own X5 recording.

The guide will specify the output frame and timestamp convention. Converting a
camera or IMU/body trajectory into an end-effector trajectory requires the
corresponding calibrated rigid transform.

## License

See [LICENSE](LICENSE) for the GNU General Public License, version 3.
Third-party components will retain their applicable licenses and attribution
when integrated. Vendor SDKs and datasets require their own distribution terms;
the code license does not grant rights to those materials.
