# Raw CAN arm integration

Arm (Raw CAN) provides offline joint/TCP planning, measured-state previews,
position hold, gravity-compensated hand-guiding, and GP80/GR80 operation through
the `hex-arm` library. It owns the application's exclusive CAN transport lease.
Stop `hex-controller` and other motor-control programs on that bus before
initializing this workspace. Its Meow Motor backend is separate from the
controller's CiA402 actuator path.

## Imported sources

The integration branch is `integration/raw-can-arm`. Three commits from
`lk888l/hex-gui` were imported with their original author and `cherry-pick -x`
provenance:

| Source commit | Change |
| --- | --- |
| `4079b5c` | Initial Raw CAN arm workspace |
| `6babd24` | Batch initialization, priority brake/release, preview and session handling |
| `70c45e7` | Model-dependent folded calibration pose |

The common ancestor was `6f31b9d`. Existing HachiMeow branding, HPM IMU capture,
and OPEN/V3 OTA changes remain on this branch. Subsequent integration fixes
are separate from the colleague's commits.

The dependencies were first cloned without source modifications:

| Local checkout | Source snapshot | Origin after cloning |
| --- | --- | --- |
| `../hex-arm` | `lhb/hex-arm` at `2fc4538` via the GitLab SSH endpoint | `git@github.com:hachimeow/hex-arm.git` |
| `../hex-descriptions-lk888l` | `lk888l/hex-descriptions`, default `main` at `8518412` | `git@github.com:hachimeow/hex-descriptions.git` |

Both retain a `source` remote pointing to the original repository. The existing
`../hex-descriptions` checkout and its uncommitted product/tool work were not
replaced.

The current description source is `../meow-descriptions`, with SSH origin
`git@github.com:hachimeow/meow-descriptions.git`. It was initialized from the
colleague's `fix` branch at `a554db2b48b43471876c15525ff496f7f901327f` and retains
the original repository as its `source` remote. Commit
`bf21b7487655339397f826d2716c2e83612ee4d3` adds HachiMeow metadata and records
the Firefly coordinate migration as description version 2.0.0. Commit
`f1e5fcaaa51a664365cc348dc436a90cfe6d9270` imports `898b0ee` from
`hex-meow/hex-descriptions#1`, preserving its author and provenance. It updates
the GR80 input angle convention and mass; Firefly 2.0.0 metadata is retained.
URDF and mesh files are byte-identical to that PR's resource snapshot.

## Build inputs

The GUI uses a sibling `../hex-arm` checkout. Its reviewed revision is
`5c81e640c7d439388ab08cfb91dab5dd4c257fb5`. It includes the replacement of the
library's sibling-path `hex-motor` dependency with the published 0.3.3 package,
the factory-calibration cache and static-friction APIs used by the GUI, and
the negative-stroke GR80 open/close fix from `8f73435`. Product regressions
select their Firefly and GR80 starting positions in the loaded model's
coordinates. This revision is merged into `main` in the HachiMeow arm repository.
The GUI and arm library therefore resolve one registry motor driver, with no
second path copy or dependency on a developer's motor checkout.

Every release-workflow job, including version metadata validation, checks out
this arm revision into `_arm` and makes a local sibling clone at `../hex-arm`.
The shared protobuf contract retains its existing pinned input.

The Cargo package remains the single application version source. Windows CI
derives a numeric MSI version from its major/minor/patch fields and supplies
it through the platform configuration. For example, application version
`1.8.0-rc.1` produces MSI package version `1.8.0`; the application and release
retain their full prerelease version.

The reviewed arm and description revisions are published to their HachiMeow
origins. The GUI bundles description assets, so an installed application and
the release workflow do not need a separate description checkout. Developers
refreshing those assets use `npm run urdf:sync` against `../meow-descriptions`.

## Description and controller conventions

The review covered source loaders, manifests, identifiers, units, calibration
defaults, and controller configuration. It did not inspect URDF file contents.
Existing tests loaded product descriptions to exercise the application APIs.

| Convention | Result |
| --- | --- |
| Product lookup | `model.yaml` remains the description contract; the Raw CAN GUI synchronizes from `meow-descriptions/products` and loads its bundled hashed resource manifest. The controller's development loader still uses its separate `hex-descriptions/products` checkout. |
| Arm coordinates | Both use `base_link`, `link_6`, and ordered `joint_1` through `joint_6`. Positions are radians, Cartesian lengths are metres, and torques are N·m. |
| Encoder conversion | The Raw CAN direct-output mapping is `q = offset + direction × 2π × encoder_rev`. Directions remain `[-1,-1,1,1,1,1]`. The bundled Firefly 2.0.0 model uses J3 offset `0`; the controller's old 1.x model uses `π/2`. Actual installation calibration still belongs to the hardware and actuator protocol. |
| GP80 | The model joint is one finger's displacement in metres. GUI commands/readouts use full opening in millimetres, consistent with the controller's `width = 2q` convention. |
| GR80 | The URDF input joint is in radians, with 0 fully closed and −0.266 fully open in the current model. Jaws and gear follow its mimic relationships. The GUI does not substitute an uncalibrated millimetre opening map; the controller's opening polynomial is also unspecified. |
| Flange attachment | The tool's `base_link` attaches at arm `link_6`, with `tcp` as its tip. |
| Calibration and transport | Direction, offsets, torque factors, gripper encoder scales, and CAN bitrate must be verified for the installed hardware. Defaults do not import a controller's complete configuration or authorize simultaneous control. |

The J3 origin rotation is intentional. The motor reports a single-turn
position in `[-0.5, 0.5)` Rev, and physical travel exceeds the URDF limits.
Starting folded and crossing the wrap boundary before the first position
sample makes the initial turn ambiguous; later host-side unwrapping cannot
recover that missing history. The rotated convention moves the boundary away
from the folded working region. GUI defaults therefore use zero host J3
offset, and folded calibration is derived from the selected model.

The current bundled resources are Firefly `2.0.0 / 82ce267537fd4e54`,
GP80 `0.2.0 / 2f7948bfb2e0dd37`, GR80 `0.0.1 / 83fd1a84a5eddf84`, and
LiftA70 `0.0.1 / 812556460ddd7b6e`. The Firefly major version records the
coordinate change; existing package names and resource URIs remain compatible.
A regression verifies that old and new folded coordinates describe the same
physical pose. Product CAN regressions choose the equivalent physical starting
posture in either coordinate convention, with unchanged motion timeouts.

The existing `../hex-controller` retains its old model, J3 limits `0..3.14`,
and `π/2` zero offset. Adopting the 2.x description there requires migrating
its limits, offsets, and presets together. Its checkout and the original
description working tree were left intact. ROS and MoveIt consumers also need
that coordinated migration before adopting Firefly 2.x. Do not transfer a 1.x
J3 offset into the new model.

## Review fixes and validation

- Preserved `hex-motor` 0.3.3, current branding, and existing IMU/OTA paths while
  resolving the import conflicts.
- Unified motor dependency resolution and added the pinned arm checkout to all
  CI jobs, so a fresh runner can reproduce the sibling source layout.
- Synchronized the rotated description from the new SSH origin, recorded its
  major version, and removed the legacy J3 default offset. Preserved regression
  coverage for folded calibration in both coordinate conventions.
- Wait for initialization to finish and disconnect the arm session before
  closing the window. Disconnect is available while the drives are enabled.
  Ending the session stops the host heartbeat. Drives configured for high
  damping on heartbeat timeout enter that mode when the timeout expires.
- After a failed activation, the session reports recovery while drive feedback
  is unavailable. The operator can also disconnect in recovery.
- Verified that planning stays off the servo task, CAN ownership is exclusive,
  brake/release supersede queued motion, and failed calibration reads are
  distinguishable from absent calibration data.

Validation: 110 frontend tests in 17 files, TypeScript checking, Vite build, and resource
hash verification passed. The GUI Rust workspace passed 422 tests with 7
existing hardware-dependent tests ignored. The arm library passed 57 tests,
including all 3 optional product regressions and the in-memory CAN path.
A separate replay of the canonical GR80 open/close regression now returns
−0.266 and 0 respectively. The pinned arm commit was fetched from its SSH
origin into a fresh checkout. No real CAN hardware commands or motion were executed.
Cross-platform packaging and loaded-hardware commissioning remain unverified.
