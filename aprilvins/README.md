# Offline tag–IMU processing on an X5 recording

This package provides a standalone offline tag–IMU processing path. It starts from the sensor package produced by [`capture/x5/prepare_input.py`](../capture/x5/README.md) and exports an estimated trajectory and tag map. Tag poses and the visual initialization are estimated from the input recording.

This Python package does not invoke the VINS-Fisheye backbone in the paper; that source and its separate build and replay instructions are provided under [`ros1/`](../ros1/README.md). The Python runner has no natural-feature VIO frontend, fixed-lag sliding window, or marginalization prior. Its whole-recording optimization and three-stage selection are a separate execution route; running this package does not by itself reproduce the paper's complete AprilVINS method or establish its reported accuracy.

## Build and run

Use Linux, Python 3.8–3.11 with pip and venv support, CMake 3.16 or newer, and a C compiler. Run these commands from the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r aprilvins/requirements.txt
cmake -S third_party/apriltag -B build/apriltag -DCMAKE_BUILD_TYPE=Release
cmake --build build/apriltag --parallel 2

python3 -m aprilvins \
  --input /path/to/session_001_input \
  --output /path/to/session_001_result
```

If you already created the environment when preparing the input, activate it and install the processing requirements. No ROS installation or Insta360 SDK is needed to process a saved package. Building the detector does not require an installation into system directories.

`--threads 4` sets the detector thread count. For a different build location, pass `--apriltag-library /path/to/libapriltag.so`. Use the library built from this repository: the Python binding matches this AprilTag source version. Choose an output directory that does not already exist.

## Recording requirements

- Unstitched, calibrated dual-fisheye images and synchronized IMU measurements, packaged by the X5 preparation tool.
- Fixed `tagCustom48h12` markers with a measured 108 mm detection border, following the [printing guide](../README.md#21-set-up-apriltags).
- At least 10 reliable visual pose estimates. Include overlapping tag observations to connect the map; each connection requires at least three co-observations.
- Usable tag geometry at least every 3 seconds. Long periods without tags are outside this initializer's supported operating range.
- Continuous IMU coverage. Gaps exceeding 50 ms are rejected before integration.

Tag count is not fixed. A single tag can define the map when it remains well observed; multiple tags extend coverage when their observations connect. The four-tag arrangement in the paper is an example.

## Processing steps

1. **Validate and detect.** Check IMU gaps before reading the image bag, then validate the bag, CSV timestamps and calibration hashes. Detect tags in both views using the bundled AprilTag detector, with decimation 2, edge refinement, and at most one corrected bit.
2. **Initialize geometry.** Lift fisheye corners onto a virtual pinhole plane and solve square PnP. Retain observations with reprojection RMSE at most 3 pixels. Build a co-observation graph, select its best-supported tag as the anchor, refine a visual bundle, and estimate body poses. Per-frame visual estimates must converge with reprojection RMSE at most 4 pixels.
3. **Optimize jointly.** Use midpoint IMU preintegration and first-order bias corrections to optimize body poses, velocities, constant gyro/accelerometer biases, gravity and tag poses. All detections passing the Hamming filter enter the joint objective under a soft-L1 loss. The visual pose gates in step 2 control initialization and pose priors; these estimates come from the same images, not independent ground truth.
4. **Check convergence and export.** Run the three fixed [policies](config/), progressing from the initial IMU weights to tighter constraints. Keep the last converged stage; stop at the first nonconverged stage. Re-express the selected trajectory and map in the refined anchor tag frame.

The solver optimizes the complete recording offline. Pose nodes are spaced by at most 0.1 seconds; observations between nodes use IMU propagation. This sampling rate is distinct from processing throughput. The policies use fixed residual scales, including visual pose priors, rather than propagating a complete IMU covariance. The supplied `imu.yaml` noise measurements remain available in the input package, but this solver does not convert them into its residual weights.

The algorithm has no sequence-name branches and does not load robot trajectories, GT, or results from other recordings. The intermediate names `reference` and `baseline` in the solver refer to the visual `tag_prior.tum` and interpolated `motion_seed.tum` generated during this run. Interpolation provides an initialization; the final output comes from joint optimization. Visual pose priors are applied only within short supported intervals (at most 0.1 s), not across long detection gaps.

## Output conventions

`trajectory.tum` contains:

```text
# timestamp_s tx_m ty_m tz_m qx qy qz qw; T_anchor_tag_body
```

| Property | Convention |
| --- | --- |
| Pose | `T_anchor_tag_body`: transform from IMU/body coordinates into anchor tag coordinates |
| Position | IMU/body origin, meters |
| Orientation | Unit quaternion, `qx qy qz qw` |
| World frame | Refined anchor tag; its ID is stored in `report.json` and `tag_map.json` |
| Tag axes | Corners `(-s,+s,0), (+s,+s,0), (+s,-s,0), (-s,-s,0)`, where `s = 0.054 m`, in detector corner order |
| Timestamps | `timestamp_ns / 1e9` from the prepared input; relative device time, not Unix time |
| Time offset | Integrate IMU at camera time `t + td`; preserve the original camera timestamp in the output |
| Temporal sampling | Both camera-interval endpoints included, with `ceil(duration / 0.1)` equal intervals |

The calibration `body_T_cam0/1` maps each camera into the IMU/body frame. A body-to-TCP calibration maps TCP coordinates into the body frame, giving `T_anchor_tcp = T_anchor_body × T_body_tcp`. No robot-specific lever arm or evaluation time shift is applied by default.

`tag_map.json` stores the optimized tag transforms in the same anchor frame. `report.json` records input and source hashes, calibration, stage selection, visual support, output duration and sampling, and wall-clock processing time. Solver bias and gravity diagnostics remain in the solver's pre-export world frame; `tag_map.json` and the exported trajectory use the refined anchor frame.

`work/` retains detections, initialization and stage logs for inspection. A failed or interrupted run retains `INCOMPLETE.txt`; `failure.json` gives the reason when available. It is not a completed result. Successful output coverage is not an accuracy measurement; accuracy evaluation needs a separately aligned reference and matching physical reference point.

## Check the implementation

From the repository root, after building the detector:

```bash
python3 -m unittest discover -s aprilvins/tests -v
```

For an external build directory, set `APRILVINS_TEST_LIBRARY` to its `libapriltag.so`. The checks cover known-tag decoding, fisheye geometry, analytical IMU motion, unsupported visual gaps, output frame transforms, and convergence selection.

## Source and license

The joint estimator, camera model, and three-stage policies come from the AprilVINS offline optimizer. The automatic tag initialization and detector binding come from the X5 processing service. This package connects those components to the public input format and gives them a local command-line entry point. It also normalizes exported poses against the final refined anchor tag.

AprilVINS code is licensed under [GPL v3](../LICENSE). X5 input tools retain their [MIT license](../capture/x5/LICENSE). The bundled detector retains its [BSD 2-Clause license](../third_party/apriltag/LICENSE.md).
