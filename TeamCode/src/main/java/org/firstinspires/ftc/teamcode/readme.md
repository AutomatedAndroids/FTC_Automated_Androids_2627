# TeamCode: robot code guide (read this first)

FTC **DECODE (2025-2026)** robot. Mecanum drive, goBILDA Pinpoint odometry, Limelight 3A for
AprilTags, and a **fixed shooter** (no turret: the whole robot turns to aim). Everything the team
writes lives under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. The
`FtcRobotController` module is the stock FTC SDK app and its samples. Don't edit it.

## Build / stack

| Thing | Version / where |
|---|---|
| FTC SDK | 11.2.1 (`build.dependencies.gradle`) |
| Pedro Pathing | 3.0.2 (`com.pedropathing:revhub`), AutoTune `tuning:1.0.3-beta.1` (1.0.2 registers no procedures) |
| FTCLib | core 2.1.1 (`GamepadEx`, controllers) |
| Gradle | wrapper 9.1.0, Android Studio JBR as JDK |

Compile check from WSL (the Android SDK lives on the Windows side):
```
cmd.exe /c "set JAVA_HOME=C:\Program Files\Android\Android Studio\jbr&& gradlew.bat :TeamCode:compileDebugJavaWithJavac --offline -q"
```
Note: `git status` shows almost every SDK file as modified. Those are **line-ending (CRLF) changes
only**, with no real content differences. Don't commit them by accident. Branches: `master` (main), `testing`.

## Package layout

```
teamcode/
├── opmodes/                      OpModes shown on the Driver Station
│   ├── RobotTeleop.java          abstract TeleOp, all driver logic (see Controls)
│   ├── BlueTeleop / RedTeleop    1-line subclasses: isRed() picks the alliance
│   ├── blueCornerShoot.java      "Blue Corner Shoot" auto: paths + timed shoot (used at scrimmage)
│   ├── BlueCorner.java           "Blue Corner" auto: short park path
│   ├── RobotAutonomous.java      example auto: path + AprilTag relocalization + aim at goal
│   ├── ShooterConstants.java     shooter velocity PIDF (TUNED=false -> SDK defaults)
│   ├── ShooterPidTuner.java      live PIDF tuner for the "shoot" motor (Debug group)
│   ├── PinpointDiagnostic.java   raw Pinpoint encoders/pose (Debug group)
│   ├── TurretTest.java           turret motor between 2 editable encoder positions (Debug group;
│   │                             TURRET_MOTOR_NAME is blank until the motor is configured)
│   └── runMotor.java             spins a motor named "motor" at full power (bench test)
├── pedro/
│   ├── Constants.java            Pedro 3 config: motor names/directions, Pinpoint pod offsets,
│   │                             Foresight follower gains (from AutoTune). Constants.create(hw) -> Follower
│   ├── Tuning.java + procedures/ AutoTune procedures (http://192.168.43.1:10158 on robot Wi-Fi)
│   ├── FieldNavigator.java       pure-geometry obstacle-avoiding route planner (Dijkstra over
│   │                             inflated obstacle corners); used by TeleOp D-pad auto-drive
│   ├── GoalAligner.java          fixed-shooter aim at the alliance basket (heading math + PD turn)
│   └── PoseStorage.java          static Pose handed from auto -> TeleOp
└── vision/
    ├── LimelightAprilTagSubsystem.java  thin Limelight3A wrapper (pipeline 0, 100 Hz poll),
    │                                    tx/ty/ids, cached LLResult, legacy MegaTag2 pose helper
    ├── VisionConstants.java             ** Limelight mount (x, y, z, yaw, pitch) **, goal tag
    │                                    field positions, relocalization filter settings
    └── AprilTagLocalizer.java           corrects Follower X/Y when a goal tag is visible
```

## Hardware map names (must match the Driver Station config)

| Name | Device | Used in |
|---|---|---|
| `flmotor` `frmotor` `blmotor` `brmotor` | drive motors (left side REVERSE) | `pedro/Constants` |
| `pinpoint` | goBILDA Pinpoint (4-bar pods) | `pedro/Constants` |
| `limelight` | Limelight 3A | `LimelightAprilTagSubsystem` |
| `shoot` | shooter motor (DcMotorEx, velocity mode, 28 ticks/rev) | TeleOp, autos, PID tuner |
| `feed` | feeder motor | TeleOp, autos |
| `intake` | intake motor (REVERSE) | TeleOp, autos |
| `shooterball` | servo (big/small positions, hood-like) | TeleOp |

## Coordinates (important)

- **Pedro field frame**, inches, origin = blue-side bottom-left wall corner, field measured as
  **141.5 in** (not 144). Center = **70.75** (`VisionConstants.FIELD_CENTER_IN`,
  `RobotTeleop.MIRROR_X`). Heading in radians, CCW positive, 0 = +x.
- **Red = blue mirrored across x = 70.75**: `x -> 141.5 - x`, `heading -> 180° - heading`.
  TeleOp targets are written as blue values and mirrored by `alliancePose()`.
- Goals (baskets) are in the top corners: blue goal tag 20 ≈ (15.1, 129.1), red goal tag 24 ≈
  (126.4, 129.1), height 29.5 in. These come from the SDK's `AprilTagGameDatabase` (FTC frame,
  origin at center), converted with `VisionConstants.ftcToPedro`: `pedroX = ftcY + 70.75`,
  `pedroY = 70.75 - ftcX`. Obelisk tags 21-23 are never used for localization.
- **Robot frame**: +X forward, +Y left, origin = robot center (the point Pinpoint pod offsets
  are measured from).
- `follower.manual(forward, strafe, turn)`: +strafe = left, +turn = CCW (left).
  `GamepadEx.getLeftY()` is already un-inverted; TeleOp uses `strafe = -leftX`, `turn = -rightX`.

## Pose pipeline

1. Auto starts from a hard-coded pose, writes `PoseStorage.pose` every loop.
2. TeleOp starts from `PoseStorage.pose`, or `BLUE_DEFAULT_START` (mirrored) if no auto ran
   since the app started (telemetry shows "DEFAULT START").
3. Each loop: `follower.update()` -> `limelight.updateRobotYaw(...)` -> `limelight.update()` ->
   `tagLocalizer.update(follower)`. Keep this order.

### AprilTag relocalization (`vision/AprilTagLocalizer`)
- Uses only goal tags (20/24). Distance = length of the tag's 3D camera-space position (PnP),
  flattened using tag height and `CAMERA_Z_IN`. Fallback if no 3D pose: `(tagZ - camZ)/tan(pitch + ty)`.
- Field bearing = robot heading + `CAMERA_YAW_DEG` - tx. Camera pos = tag - dist·(cos, sin).
  Robot center = camera pos - mount offset rotated by heading. `robotPoseFromTag` is pure math.
- **Only X/Y are corrected. Heading always comes from the Pinpoint IMU.**
- Filters: frame staleness, turn rate, speed, max distance, N consecutive agreeing frames,
  then blends (`CORRECTION_GAIN`), or snaps if more than `SNAP_IN` off. All in `VisionConstants`.
- Does **not** depend on the camera pose set in the Limelight web UI. The older
  `LimelightAprilTagSubsystem.getFieldPoseMT2()` does, and is no longer used by any OpMode.

### Limelight mount: fill in `vision/VisionConstants.java`
`CAMERA_X_IN` (forward of center), `CAMERA_Y_IN` (left of center), `CAMERA_Z_IN` (lens height
above the floor), `CAMERA_YAW_DEG` (0 = faces forward, 180 = faces back), `CAMERA_PITCH_DEG`
(up-tilt, used only for the fallback). **The current values are placeholders.**

## Goal aim (`pedro/GoalAligner`)
- Target heading = atan2(goal - robot) - `SHOOTER_HEADING_OFFSET_DEG` (set 180 if the shooter
  fires out the back). Aim point `BLUE_GOAL_X/Y` defaults to the blue goal tag position, and red
  is mirrored.
- TeleOp: `turnPower(pose, omega)` = PD (`KP`, `KD`), with min power, clamp and `TOLERANCE_DEG`.
- Auto: `follower.hold(aligner.aimPose(pose))` uses Pedro's tuned heading controller.

## TeleOp controls (`RobotTeleop`)

| Pad | Input | Action |
|---|---|---|
| 1 | left stick / right stick X | robot-centric drive / turn (deadzone 0.05) |
| 1 | **hold RB** | **aim at basket**: aligner owns turn, sticks still translate; rumble when aligned; cancels auto-drive |
| 1 | D-pad left / right | auto-drive to shoot spot / far side via FieldNavigator (any stick cancels) |
| 1 | A | toggle `shooterball` servo big/small |
| 1 | X | toggle intake |
| 1 | Y | shoot cycle on/off: spin to target RPM, wait stable, pulse feeder (sticks cancel) |
| 2 | hold X | reverse intake |
| 2 | RB / LB | shooter target RPM ±50 |
| 2 | D-pad L/R, D/U | live-tune servo small / big positions |

## Shooter PID Tuner controls (`ShooterPidTuner`, all gamepad 1, robot doesn't drive)

| Input | Action |
|---|---|
| A | shooter on/off at target RPM |
| Y | step test: target toggles between target and target - drop every 3 s |
| hold X | full power to measure max speed; on release sets F = 32767 / max ticks/s |
| hold B | fire balls (intake + feeder, only while the shooter is on); shows RPM dip and recovery time |
| D-pad up/down | select P / I / D / F / target rpm / step drop |
| D-pad right/left | increase / decrease the selected value (applied live) |
| RB / LB | step size x10 / ÷10 |

Copy the final P/I/D/F from telemetry into `ShooterConstants`, then set `TUNED = true`.

## Known TODO / gotchas
- `ShooterConstants.TUNED = false`: run Shooter PID Tuner, then paste the values in.
- `FieldNavigator.OBSTACLES`, `BLUE_SHOOT`, `BLUE_FAR_SIDE` and auto poses were measured by the team. Don't
  "fix" them to nominal field values.
- `RobotAutonomous` start/end poses are placeholders (0,0 -> 24,0).
- `blueCornerShoot` doesn't relocalize or aim yet. Copy the `updateLocalization` / `alignToGoal`
  pattern from `RobotAutonomous` if needed.
- When pasting Pedro Visualizer exports, don't paste its `Paths` class (it clashes with
  `com.pedropathing.api.Paths`).
