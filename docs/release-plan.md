# Source release plan

The first release will cover the Insta360 X5 and AprilVINS path. PICO tracking,
Insight9 capture, and robot replay are optional extensions rather than
dependencies of the first example.

## Verification milestones

| Milestone | Required result | Status |
| --- | --- | --- |
| Source and result correspondence | Identify the paper version, source commit, calibration, input preparation, solver policies, commands, and output records for each supported route. | In progress |
| Example without capture hardware | Run a redistributable example from a clean environment and obtain a valid trajectory and visualization. | Pending |
| Own-recording guide | Document printing, calibration, synchronization, X5 recording, preprocessing, and conversion using one consistent data contract. | Pending |
| Attribution and distribution | Preserve upstream notices and establish distribution terms for each included module and example. | Pending |
| Release candidate | Verify the exact checkout using the published commands and record supported environments and known limitations. | Pending |

## Execution routes

Historical benchmark reproduction and processing a new recording have different
input requirements. The release must identify the initialization, reference
generation, and optimization stages used by each route. A benchmark result must
remain traceable to its original inputs and evaluation protocol.

The first working example should be verified before expanding the tutorial or
adding optional hardware branches. Packaging changes should preserve the
selected algorithm and parameters; algorithm revisions require separate
validation.

## Data and trajectory contracts

The runnable guide must specify:

- tag family, IDs, printing scale, and the measured border used as tag size;
- camera models, camera-to-IMU extrinsics, clock units, and time offsets;
- the supported raw recording format and required files;
- trajectory coordinate frame, physical reference point, units, and quaternion order;
- the transform needed for end-effector output;
- failure states, output sampling rate, and measured processing time.

Ground truth is an evaluation input, not a substitute for missing sensor data.
Evaluation must state the association and alignment procedure and the time
intervals supported by its reference. Output sampling rate does not establish
real-time processing performance.
