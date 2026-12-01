# MILD & AprilVINS

[Paper (arXiv)](https://arxiv.org/abs/2610.09857) · [Project website](https://mild-web.github.io/)

Official toolkit for AprilTag-assisted visual-inertial localization, with
Insta360 X5 capture, calibration, tag printing, and trajectory export.

## Release status

The reproducible source release is being prepared. This checkout currently
contains repository documentation; runnable code and example data have not yet
been integrated. See the [release plan](docs/release-plan.md) for scope and
verification requirements.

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
