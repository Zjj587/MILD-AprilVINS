<h1 align="center">MILD &amp; AprilVINS</h1>

<p align="center">
  <a href="https://arxiv.org/abs/2610.09857"><img src="https://img.shields.io/badge/arXiv-2610.09857-b31b1b.svg" alt="Paper on arXiv"></a>
  <a href="https://mild-web.github.io/"><img src="https://img.shields.io/badge/Project-Website-2563eb.svg" alt="Project website"></a>
  <a href="https://mild-web.github.io/assets/videos/supplementary/icra_supplementary_video_v8.mp4"><img src="https://img.shields.io/badge/Demo-Video-8b5cf6.svg" alt="Supplementary video"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPL--3.0-64748b.svg" alt="Code license: GPL v3"></a>
</p>

<p align="center">
  <strong>Towards Accurate End-Effector Localization<br>for UMI-Style Robotic Manipulation Teaching</strong>
</p>

<p align="center">
  Junjie Zhang, Deteng Zhang, Zhisong Xu, Bo Sun,<br>
  Liuyang Li, Yihong Tian, Jie Yin
</p>

MILD benchmarks localization during close-range manipulation. AprilVINS combines fisheye vision, inertial measurements, and AprilTags to recover trajectories in marker-equipped teaching workspaces. The planned source release covers Insta360 X5 capture, calibration, tag preparation, and trajectory export.

> [!NOTE]
> **Source release in preparation.** This repository currently contains documentation. Runnable code and example data are being prepared; see [Release status](#release-status) for what is available now.

[Overview](#overview) · [Demos](#demos) · [Workflow](#workflow) · [Release status](#release-status) · [Citation](#citation)

## Overview

### MILD: evaluating manipulation trajectories

The [paper](https://arxiv.org/abs/2610.09857) introduces **86 real-world sensor recordings across 15 tabletop tasks**, captured with Insta360 X5 and Insight9, alongside the MILD-Sim simulation subset. The benchmark measures both trajectory error and time completion against each execution's robot end-effector reference.

<p align="center">
  <a href="https://mild-web.github.io/#videos">
    <img src="https://mild-web.github.io/assets/images/figures/mild_overview.jpg" alt="MILD acquisition platform, workspace variants, and representative manipulation tasks" width="100%">
  </a>
</p>

<p align="center"><em>MILD acquisition setup and representative tabletop tasks. Open the image to browse the recording gallery.</em></p>

### AprilVINS: AprilTag-assisted visual-inertial localization

AprilVINS estimates tag geometry within each recording, without a pre-surveyed tag map. The method checks tag priors before admitting them and guards export of the optimized trajectory. The diagram below presents the method described in the [paper](https://arxiv.org/abs/2610.09857).

<p align="center">
  <a href="https://mild-web.github.io/assets/images/figures/aprilvins_pipeline.jpg">
    <img src="https://mild-web.github.io/assets/images/figures/aprilvins_pipeline.jpg" alt="AprilVINS method overview with visual-inertial estimation, AprilTag geometry, prior admission, and guarded trajectory output" width="100%">
  </a>
</p>

<p align="center"><em>AprilVINS method overview. Click to view the full-size figure.</em></p>

## Demos

Explore the existing demonstrations on the project website:

| Explore | What you will see |
| --- | --- |
| [Supplementary video](https://mild-web.github.io/assets/videos/supplementary/icra_supplementary_video_v8.mp4) | An overview of MILD and AprilVINS. |
| [Recording gallery](https://mild-web.github.io/#videos) | Sensor clips organized by task, scene, and sensor, including MILD-Sim. |
| [Trajectory comparisons](https://mild-web.github.io/#event-zooms) | Estimated paths alongside recorded TCP references, with error and time-completion metrics. |
| [Prepare AprilTags](https://mild-web.github.io/#print-apriltags) | Printable markers for setting up a capture workspace. |

## Workflow

The first source release focuses on the **Insta360 X5 → AprilVINS → TUM trajectory** path:

| Step | Output |
| --- | --- |
| **1. Print tags** and check their physical dimensions. | Known tag family, IDs, and measured size. |
| **2. Calibrate** the cameras and IMU. | Intrinsics, extrinsics, and time alignment. |
| **3. Record** the demonstration. | Synchronized fisheye images and IMU measurements. |
| **4. Prepare and validate** the recording. | An input bundle ready for estimation. |
| **5. Run AprilVINS.** | An estimated trajectory with its frame and timestamp convention. |
| **6. Export and inspect.** | TUM poses and trajectory visualization. |

Two quickstarts are planned: **run a small example without capture hardware**, then **process your own X5 recording**. End-effector output requires the calibrated rigid transform from the estimated camera or IMU/body frame to the robot TCP.

## Release status

| Resource | Availability |
| --- | --- |
| Paper | [Available on arXiv](https://arxiv.org/abs/2610.09857). |
| Videos, trajectory comparisons, and tag printing | [Available on the project website](https://mild-web.github.io/). |
| Runnable source and installation guide | In preparation. |
| Minimal example and own-recording guide | In preparation. |
| Dataset downloads and evaluation manifests | Pending release. |

See the [release plan](docs/release-plan.md) for the scope and verification milestones. Installation commands will accompany the validated source release.

## Citation

If you use MILD or AprilVINS in your research, please cite:

```bibtex
@misc{zhang2026mildaprilvins,
  title         = {Towards Accurate End-Effector Localization for UMI-Style Robotic Manipulation Teaching},
  author        = {Junjie Zhang and Deteng Zhang and Zhisong Xu and Bo Sun and Liuyang Li and Yihong Tian and Jie Yin},
  year          = {2026},
  eprint        = {2610.09857},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO},
  url           = {https://arxiv.org/abs/2610.09857}
}
```

## License

See [LICENSE](LICENSE) for the GNU General Public License, version 3. Third-party components will retain their applicable licenses and attribution when integrated. Vendor SDKs and datasets require their own distribution terms; the code license does not grant rights to those materials.
