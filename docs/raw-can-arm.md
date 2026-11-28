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
replaced. The new description checkout also retains the colleague's `fix`
branch at `a554db2` for a later coordinated model migration.

## Build inputs

The GUI uses a sibling `../hex-arm` checkout. Its reviewed revision is
`f64a5fff4cf89952cfb2349ee4f1d98becaf6a5a`. That revision replaces the original
library's sibling-path `hex-motor` dependency with the published 0.3.3 package.
The GUI and arm library therefore resolve one registry motor driver, with no
second path copy or dependency on a developer's motor checkout.

Every release-workflow job, including version metadata validation, checks out
this arm revision into `_arm` and makes a local sibling clone at `../hex-arm`.
The shared protobuf contract retains its existing pinned input.

The new `hachimeow/hex-arm` origin returned `Repository not found` during the
integration check. Create the repository or grant access, then push the reviewed
arm revision before running remote GUI CI. No repository was pushed as part of
this integration.

## Description and controller conventions

The review covered source loaders, manifests, identifiers, units, calibration
defaults, and controller configuration. It did not inspect URDF file contents.
Existing tests loaded product descriptions to exercise the application APIs.

| Convention | Result |
| --- | --- |
| Product lookup | `model.yaml` remains the description contract; the controller's development loader uses sibling `hex-descriptions/products`, while the installed GUI uses its hashed resource manifest. |
| Arm coordinates | Both use `base_link`, `link_6`, and ordered `joint_1` through `joint_6`. Positions are radians, Cartesian lengths are metres, and torques are N·m. |
| Encoder conversion | The Raw CAN direct-output mapping is `q = offset + direction × 2π × encoder_rev`. Its bundled-model defaults match the controller's directions `[-1,-1,1,1,1,1]` and J3 offset `π/2`. Actual installation calibration still belongs to the hardware and actuator protocol. |
| GP80 | The model joint is one finger's displacement in metres. GUI commands/readouts use full opening in millimetres, consistent with the controller's `width = 2q` convention. |
| GR80 | The joint is one jaw's angle in radians. The GUI does not substitute an uncalibrated millimetre opening map; the controller's opening polynomial is also unspecified. |
| Flange attachment | The tool's `base_link` attaches at arm `link_6`, with `tcp` as its tip. |
| Calibration and transport | Direction, offsets, torque factors, gripper encoder scales, and CAN bitrate must be verified for the installed hardware. Defaults do not import a controller's complete configuration or authorize simultaneous control. |

The colleague's description `fix` commit declares a changed J3 origin/limit
convention but leaves Firefly at description version `1.1.0`. Its product
manifest still lists that zero-point migration as requiring a coordinated
major version and controller changes. The current controller model retains
J3 limits `0..3.14` and a `π/2` zero offset.

The integration consequently retains the GUI's previous resource snapshot:
Firefly `1.1.0 / 7a14c706b9ad102d`, GP80 `0.2.0 / 2f7948bfb2e0dd37`, and
GR80 `0.0.1 / 44718ccc3740b630`. The imported code still derives folded poses
for both coordinate conventions. A regression constructs the proposed
coordinate change in memory without replacing canonical product files.
Do not copy existing zero offsets into an imported model with a changed joint
origin. Coordinate migration, semantic versioning, controller limits/presets,
and re-synchronized GUI resources should be reviewed together.

## Review fixes and validation

- Preserved `hex-motor` 0.3.3, current branding, and existing IMU/OTA paths while
  resolving the import conflicts.
- Unified motor dependency resolution and added the pinned arm checkout to all
  CI jobs, so a fresh runner can reproduce the sibling source layout once the
  dependency commit is available remotely.
- Kept the canonical resource snapshot and controller-compatible J3 default;
  preserved tests for both old and proposed folded calibration conventions.
- Blocked window close during initialization and for an open arm session. An
  enable request can be queued before the driver's active flag changes, so the
  active flag alone was insufficient. Release and disconnect before closing.
- Removed the inference that an offline node is Disabled. Failed activation
  without telemetry stays in recovery and cannot authorize session close.
- Verified that planning stays off the servo task, CAN ownership is exclusive,
  brake/release supersede queued motion, and failed calibration reads are
  distinguishable from absent calibration data.

Validation: 17 frontend test files, TypeScript checking, Vite build, and resource
hash verification passed. The GUI Rust workspace passed 406 tests with 7
existing hardware-dependent tests ignored. The arm library passed its 37
ordinary/documentation tests and all 3 optional product regressions, including
the in-memory CAN path. No real CAN hardware commands or motion were executed.
Cross-platform packaging and loaded-hardware commissioning remain unverified.
