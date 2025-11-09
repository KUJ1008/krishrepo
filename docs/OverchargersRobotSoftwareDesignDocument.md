# Overchargers Robot Software Design Document

> Companion to `Overchargers Robot Hardware Design Document`. Refer there for chassis, mechanism, and electrical design details complementing the software architecture described here.

## 1. Introduction

### 1.1 Purpose
This design document captures the software architecture, subsystem interactions, and control logic for the Overchargers robot used in FTC Decode season gameplay. It enables mentors, reviewers, and student developers to understand how the codebase coordinates hardware, automation assists, and operator feedback.

### 1.2 Scope
The content covers the LinearOpMode-based `SimpleIntegratedTeleOpMode`, all supporting subsystems (`Drive`, `Intake`, `Transfer`, `Outtake`, `Vision`, `Status`, `Telemetry`, `DataLogger`, `AlignmentController`, `BallisticCalculator`), and relevant control algorithms. Mechanical design considerations and unrelated autonomous routines are out of scope.

### 1.3 References
- FTC SDK (v8.x) LinearOpMode APIs.
- FTC Dashboard for telemetry streaming and runtime configuration.
- VisionPortal AprilTag processor documentation.
- TeamCode repository subsystems under `org.firstinspires.ftc.teamcode.subsystems`.
- InfluxDB/Grafana setup described in the project `README.md`.
- Overchargers Robot Hardware Design Document (`docs/OverchargersRobotHardwareDesignDocument.md`).

### 1.4 Definitions and Acronyms
- **FTC** – FIRST Tech Challenge.
- **OpMode** – FTC operational mode class executed on the control hub.
- **PD / PIDF** – Proportional-Derivative (alignment controller) / Proportional-Integral-Derivative with Feedforward (flywheel velocity control).
- **FTC Dashboard** – Web UI for live telemetry and editable `@Config` parameters.
- **VisionPortal** – FTC vision framework providing AprilTag detection.
- **Auto-aim** – Automated targeting pipeline combining AprilTag pose, ballistic solver, and shooter controls.
- **InfluxDB** – Time-series database used by `DataLogger` for subsystem telemetry.

## 2. System Overview
The system delivers a single-driver experience that blends manual control with automation for intake, transfer, alignment, and shooting so the robot can score AprilTag-referenced targets quickly and reliably. Its primary users are the FTC driver and operator using standard gamepad inputs while monitoring feedback through the Driver Station app and FTC Dashboard; mentors and developers tune behavior via dashboard-configurable parameters, subsystem APIs, and analytics dashboards fed by InfluxDB/Grafana. The software runs on a REV Control Hub executing the FTC SDK (v8.x) and driving REV Expansion Hub peripherals, a GoBILDA mecanum drivetrain, dual flywheel launchers with angle servos, Logitech/FTC-class gamepad controllers, and a VisionPortal-compatible HD USB webcam. Within the broader competition software ecosystem, this TeleOp complements autonomous routines, diagnostic utilities, and data analysis tools, and its modular subsystems act as reusable components for other OpModes.

The architecture follows a layered design with a procedural control loop at the top and modular subsystems underneath. `SimpleIntegratedTeleOpMode` forms the presentation/coordination layer: it reads gamepad inputs, manages mode state (auto-aim, alignment, emergency stop), and sequences subsystem calls roughly every 20 ms. Beneath it, cohesive subsystem modules encapsulate hardware-specific logic: the Drive, Intake, Transfer, Outtake, Vision, Status, and Telemetry subsystems expose high-level APIs while hiding device configuration and state machines. Supporting utilities such as `AlignmentController`, `BallisticCalculator`, and `DataLogger` act as service components providing control algorithms, physics calculations, and asynchronous telemetry persistence. This layered, service-assisted design keeps hardware access localized while allowing the OpMode to orchestrate behavior procedurally.

### High-Level Architecture Diagram
```mermaid
graph LR
    Gamepad((FTC Driver Station<br/>Gamepad Inputs)) -->|Commands| TeleOp[SimpleIntegrated<br/>TeleOpMode]
    TeleOp -->|Drive Vectors| DriveSubsystem
    TeleOp -->|Intake Commands| IntakeSubsystem
    TeleOp -->|Conveyor Commands| TransferSubsystem
    TeleOp -->|Shooter Commands & State| OuttakeSubsystem
    TeleOp -->|Vision Update Requests| VisionSubsystem
    VisionSubsystem -->|Pose Data| BallisticCalculator
    VisionSubsystem -->|Bearing Error| AlignmentController
    VisionSubsystem -->|Target Detection| StatusSubsystem
    TeleOp -->|Alignment Commands| AlignmentController
    AlignmentController -->|Turn Correction| DriveSubsystem
    TeleOp -->|Trajectory Solve Request| BallisticCalculator
    BallisticCalculator -->|Calculated Angle & Velocity| OuttakeSubsystem
    TeleOp -->|Status Updates| StatusSubsystem
    TeleOp -->|Telemetry Payloads| TelemetrySubsystem
    TelemetrySubsystem -->|Dashboard & DS| Dashboard[(FTC Dashboard<br/>Driver Station)]
    TeleOp -->|Metrics| DataLogger
    DataLogger -->|Time-Series Data| InfluxDB[(InfluxDB / Grafana)]
```

### External Interfaces
- **Hardware Interfaces**: REV Control Hub/Expansion Hub motor ports driving mecanum drive motors; CR servos for intake and conveyor; DcMotorEx flywheel pair; positional servos for outtake angle and ball pusher; servo-controlled RGB status light; USB webcam feeding VisionPortal.
- **Software Interfaces**: FTC SDK LinearOpMode APIs, REV hardware abstractions (`DcMotor`, `DcMotorEx`, `Servo`, `CRServo`), VisionPortal AprilTag processor, FTC Dashboard telemetry/config interface, InfluxDB Java client for `DataLogger`.
- **Communication Interfaces**: Internal hub bus (I2C/SPI handled by REV SDK), USB UVC stream for camera, Wi-Fi link serving FTC Dashboard and InfluxDB/Grafana telemetry endpoints, driver station to robot controller gamepad telemetry channel.

### Data Flow
Driver inputs from the gamepad enter the OpMode, where state toggles and analog values are interpreted. The OpMode dispatches drive vectors to `DriveSubsystem`, conveyor commands to `IntakeSubsystem`/`TransferSubsystem`, and shooting targets to `OuttakeSubsystem`. Simultaneously, `VisionSubsystem` captures AprilTag detections, passing pose data to the OpMode and `BallisticCalculator`. Calculated trajectories and PD corrections flow to `OuttakeSubsystem` and `DriveSubsystem`, respectively. Subsystems report status back to `TelemetrySubsystem`, which aggregates readings for the Driver Station and FTC Dashboard; `DataLogger` consumes periodic snapshots for persistence. The resulting outputs are motor powers, servo positions, LED states, telemetry packets, and logged metrics.

```mermaid
sequenceDiagram
    participant Driver as Gamepad
    participant TeleOp as SimpleIntegrated<br/>TeleOpMode
    participant Vision as VisionSubsystem
    participant Ballistics as BallisticCalculator
    participant Alignment as AlignmentController
    participant Drive as DriveSubsystem
    participant Intake as Intake/Transfer
    participant Shooter as OuttakeSubsystem
    participant Telemetry as TelemetrySubsystem
    participant Logger as DataLogger

    Driver->>TeleOp: Stick/Trigger/Button states
    TeleOp->>Vision: request latest pose
    Vision-->>TeleOp: AprilTag pose (bearing, range)
    TeleOp->>Ballistics: compute angle & velocity
    Ballistics-->>TeleOp: target angle, velocity
    TeleOp->>Alignment: calculate turn correction
    Alignment-->>TeleOp: turn correction
    TeleOp->>Drive: forward, strafe, turn+correction
    TeleOp->>Intake: toggle/set conveyor power
    TeleOp->>Shooter: set angle, update firing
    TeleOp->>Telemetry: subsystem status snapshot
    Telemetry-->>Driver: dashboard + DS telemetry
    TeleOp->>Logger: enqueue metrics
    Logger-->>Logger: async write to InfluxDB
```

## 4. Subsystem Overview
| Subsystem | Purpose | Hardware | Key Functions | Interactions |
|-----------|---------|----------|---------------|--------------|
| `DriveSubsystem` | Manage holonomic drive | 4 × DC motors (`frontLeft`, `frontRight`, `backLeft`, `backRight`) | `init`, `drive`, `stop`, encoder getters, periodic logging | Invoked every loop; receives optional align correction; logs to `DataLogger`. |
| `IntakeSubsystem` | Collect game elements | CR servo `intakeServo` | `start`, `reverse`, `stop`, `setPower` | Toggles with driver B button; status shown on telemetry. |
| `TransferSubsystem` | Conveyor to launcher | CR servo `conveyorServo` | `forward`, `reverse`, `stop`, `setPower` | Synchronized with intake toggle or trigger override. |
| `OuttakeSubsystem` | Flywheel shooter & pusher | 2 × DcMotorEx (left/right launcher), angle servo, pusher servo | `setAngle`, `setVelocity`, `updateFiring`, state queries | Consumes ballistic/manual targets; drives LED feedback; relies on motor PIDF. |
| `BallisticCalculator` | Projectile calculations | Virtual | `calculate`, accessors for angle/velocity/distance | Uses AprilTag pose, informs outtake + telemetry. |
| `VisionSubsystem` | AprilTag detection | Webcam via VisionPortal | `init`, `update`, pose getters | Supplies alignment error + ballistic inputs; alliance ID filtering. |
| `AlignmentController` | Heading correction | Virtual | `calculate`, `reset`, status/log methods | PD controller feeding turn correction into drive. |
| `TelemetrySubsystem` | Operator feedback | Telemetry dashboard | `displaySystemStatus`, `displayDriveStatus`, `displayBallHandling`, etc. | Centralized reporting and control reference for all subsystems. |
| `StatusSubsystem` | LED signaling | Servo-based RGB strip | `readyToFire`, `targetDetected`, `manualMode`, `redAlliance`, `blueAlliance`, etc. | Reflects robot state (mode, readiness, errors). |
| `DataLogger` | Persistent analytics | InfluxDB client, executor | `logTelemetry`, `logPerformance`, `shutdown` | Receives metrics from subsystems; async flush to database. |

## 5. Detailed Design

### 5.1 `SimpleIntegratedTeleOpMode`
- **Purpose**: Primary LinearOpMode that orchestrates subsystem initialization, driver controls, automated assists, telemetry, and lifecycle management.
- **Responsibilities**: Initialize subsystems; interpret gamepad input; toggle control modes (auto-aim, intake latch, emergency stop, alliance); coordinate subsystem updates; stream telemetry; perform cleanup.
- **Inputs / Outputs**:
  - *Inputs*: Gamepad 1 state (sticks, triggers, buttons); AprilTag pose from `VisionSubsystem`; configuration constants.
  - *Outputs*: Commands to all subsystems, telemetry data sent through `TelemetrySubsystem`, logged metrics via `DataLogger`.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `runOpMode()` | LinearOpMode entry handling setup, loop, teardown | — | — |
  | `initializeSubsystems()` | Instantiates and configures all subsystems | `hardwareMap` | Initialized subsystem objects |
  | `handleControls()` | Processes gamepad input, updates mode flags, drives motion | `gamepad1` state | Updated flags, drive/actuator commands |
  | `updateSubsystems()` | Applies current targets to subsystems, handles firing logic | Flags, vision data | Motor/servo commands, LED states |
  | `updateTelemetryDisplay()` | Builds and transmits telemetry payload | Subsystem state | Driver Station/Dashboard updates |
  | `cleanup()` | Shuts down hardware, logging, and vision | — | Released resources |
- **Interactions**: Calls each subsystem’s API every loop; consumes `VisionSubsystem` data; invokes `AlignmentController` and `BallisticCalculator`; pushes telemetry and logging events.
- **Data Structures**: Mode booleans (`autoAimEnabled`, `intakeConveyorToggle`, etc.); latched shooter targets (`latchedTargetVelocity`, `latchedTargetAngle`); button edge detection flags; loop timing counters.

### 5.2 `DriveSubsystem`
- **Purpose**: Abstracts mecanum drive hardware control and associated telemetry.
- **Responsibilities**: Initialize motors; compute normalized power distribution for mecanum drive; apply braking/stop functions; expose encoder and status data; log drive metrics.
- **Inputs / Outputs**:
  - *Inputs*: Forward, strafe, and turn requests (including alignment correction) from OpMode.
  - *Outputs*: Motor power commands; movement status; telemetry fields.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Maps drive motors, sets modes/directions | `hardwareMap` | `isInitialized` state |
  | `drive(forward, strafe, turn)` | Calculates and applies mecanum wheel powers | Double components | Motor setpoints |
  | `stop()` | Sets all motor powers to zero | — | Motors halted |
  | Query methods (`isInitialized`, `isMoving`, `getStatus`) | Report subsystem state | — | Booleans/strings |
  | Encoder getters | Return individual motor positions | — | Encoder ticks |
- **Interactions**: Receives turn correction from `AlignmentController`; `TelemetrySubsystem` displays drive state; `DataLogger` records periodic metrics.
- **Data Structures**: Hardware name constants; direction/mode enums; cached motor power fields; logging interval counters.

### 5.3 `IntakeSubsystem`
- **Purpose**: Control loop around intake CR servo used to collect game elements.
- **Responsibilities**: Initialize servo; support forward/reverse modes; clamp power values; expose running status.
- **Inputs / Outputs**:
  - *Inputs*: Toggle command from OpMode; optional analog power for manual override.
  - *Outputs*: Servo power; boolean running state for telemetry.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Binds servo and applies default direction | `hardwareMap` | `isInitialized` flag |
  | `start(double)` / `start()` | Spins intake forward | Power scalar | Servo power set |
  | `reverse(double)` / `reverse()` | Spins intake backward | Power scalar | Servo power set |
  | `stop()` | Stops intake servo | — | Servo power 0 |
  | `setPower(double)` | Direct assignment with clipping | `power` (-1..1) | Servo power applied |
- **Interactions**: OpMode manages toggle and passes to `TransferSubsystem`; telemetry displays current state in ball-handling section.
- **Data Structures**: Constants for hardware name, direction, max speed; fields `currentPower` and `isRunning`.

### 5.4 `TransferSubsystem`
- **Purpose**: Operates conveyor CR servo transporting elements to the launcher.
- **Responsibilities**: Initialize servo; support forward/reverse; allow manual power control; report running status.
- **Inputs / Outputs**:
  - *Inputs*: Latching toggle shared with intake; analog trigger differential for manual control.
  - *Outputs*: Servo power commands; status for telemetry/logging.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Maps conveyor servo | `hardwareMap` | `isInitialized` |
  | `forward(double)` / `forward()` | Runs conveyor forward | Power scalar | Servo power set |
  | `reverse(double)` / `reverse()` | Runs conveyor backward | Power scalar | Servo power set |
  | `stop()` | Stops conveyor | — | Servo power 0 |
  | `setPower(double)` | Sets raw power with clipping | `power` (-1..1) | Servo power applied |
- **Interactions**: Acts in tandem with `IntakeSubsystem`; telemetry combines intake/conveyor status; manual trigger control implemented in OpMode.
- **Data Structures**: Servo hardware constants, direction flags, `currentPower`, `isRunning`.

### 5.5 `OuttakeSubsystem`
- **Purpose**: Controls dual flywheel shooter, adjustable hood servo, and ball pusher servo via a state machine.
- **Responsibilities**: Initialize motors/servos; convert velocity targets to RPM; set hood angle; manage pusher timing; expose shooter telemetry (RPM, velocity, state).
- **Inputs / Outputs**:
  - *Inputs*: Angle/velocity targets (auto or manual); right bumper firing command; configuration parameters; latching state from OpMode.
  - *Outputs*: Motor velocity commands; servo positions; firing state transitions; telemetry data (RPM, ball velocity, pusher state).
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Configures motors (PIDF) and servos | `hardwareMap` | `isInitialized` |
  | `setAngle(double)` | Maps desired launch angle to servo position | Angle degrees | Servo position |
  | `setVelocity(double)` | Converts required ball velocity to motor RPM | Velocity (in/s) | Motor velocity commands |
  | `updateFiring(boolean, double)` | Executes firing state machine | `shouldFire`, target velocity | Motor/servo actions |
  | Conversion getters (`rpmToBallVelocity`, etc.) | Provide unit conversions | RPM/velocity | Converted values |
  | Status getters (`getLeftRPM`, `getPusherState`, etc.) | Telemetry support | — | Scalars/strings |
- **Interactions**: Consumes ballistic outputs and manual settings; communicates readiness to `StatusSubsystem`; telemetry displays shooter metrics; may trigger logging.
- **Data Structures**: @Config `Params` class (PIDF, geometry, servo positions); enum `PusherState`; fields for angle, servo position, target RPM/velocity, timing counters.

### 5.6 `BallisticCalculator`
- **Purpose**: Computes optimal launch angle/velocity using projectile physics with configurable offsets and boosts.
- **Responsibilities**: Transform camera coordinates to robot reference frame; calculate trajectory; determine reachability; expose intermediate telemetry values.
- **Inputs / Outputs**:
  - *Inputs*: Camera-frame lateral (`cameraX`) and forward (`cameraY`) distances from `VisionSubsystem`.
  - *Outputs*: Calculated launch angle, required velocity, reachability flag, diagnostic values (distance, elevation, numerator/denominator).
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | Constructor | Stores min/max ball velocity limits | Velocity bounds | Instance state |
  | `calculate(double, double)` | Performs projectile math & clamps to limits | `cameraX`, `cameraY` | Boolean `canHitTarget` |
  | Getter suite (`getCalculatedAngle`, `getRequiredVelocity`, etc.) | Access computed results | — | Scalars |
- **Interactions**: Called by OpMode before firing (when vision target available); values consumed by `OuttakeSubsystem`; telemetry displays results for tuning.
- **Data Structures**: Static tunables (`GRAVITY`, offsets, boost factors); cached fields for angle, target distance/elevation, required velocities; debug metrics (`numerator`, `denominator`).

### 5.7 `VisionSubsystem`
- **Purpose**: Manage AprilTag detection pipeline via VisionPortal and expose pose data.
- **Responsibilities**: Initialize VisionPortal/AprilTag processor; configure camera parameters; update detections each loop; track current target; provide pose metrics; close resources.
- **Inputs / Outputs**:
  - *Inputs*: `hardwareMap` for webcam; desired tag ID (red/blue) from OpMode.
  - *Outputs*: Detection flag, target ID/name, pose measurements (bearing, range, x/y/z, elevation, yaw); VisionPortal reference for dashboard streaming.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Builds processor, portal, and sets camera exposure/gain/focus | `hardwareMap` | `isInitialized` |
  | `update()` | Refreshes detection list, selects desired tag | — | `currentTarget` reference |
  | `setDesiredTagId(int)` | Switches tag filter for alliance | Tag ID | Updated filter |
  | Getter suite (`hasTarget`, `getTargetBearing`, `getTargetRange`, etc.) | Provide pose metrics | — | Scalars |
  | `close()` | Stops streaming and releases camera | — | Freed resources |
- **Interactions**: Supplies pose data to OpMode, `BallisticCalculator`, `AlignmentController`, and `TelemetrySubsystem`; optionally streams video to FTC Dashboard.
- **Data Structures**: Nested `Params` (camera settings, intrinsics); references to `VisionPortal`, `AprilTagProcessor`, `AprilTagDetection`; current target state.

### 5.8 `AlignmentController`
- **Purpose**: PD-based heading controller with detection hysteresis and logging for auto-alignment.
- **Responsibilities**: Compute proportional/derivative correction; enforce deadband/tolerance; apply acceleration limits and minimum power; track alignment stability; log performance metrics.
- **Inputs / Outputs**:
  - *Inputs*: Bearing error (degrees), AprilTag detection flag.
  - *Outputs*: Turn correction command; status flags (aligned, in deadband, target lost); logging data.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Resets controller, logs parameter set | `hardwareMap` | Initialized state |
  | `calculate(double, boolean)` | Produces turn correction with filtering | Error, detection flag | Correction scalar |
  | `reset()` | Clears internal state when alignment idle | — | Reset fields |
  | Status getters (`isAligned`, `isActive`, `getStatus`, etc.) | Telemetry-friendly status | Error/detection as needed | Flags/strings |
  | Logging helpers (`logAlignmentStatus`, etc.) | Ship controller metrics to InfluxDB | Error, detection, loop time | Log entries |
- **Interactions**: Called by OpMode when left bumper held and target detected; outputs turn correction to `DriveSubsystem`; logging executed via `DataLogger`.
- **Data Structures**: `Params` @Config (gains, deadband, tolerances); counters for consecutive aligned/no-detection frames; last error/time; filtered derivative; min/max acceleration limits.

### 5.9 `TelemetrySubsystem`
- **Purpose**: Centralizes telemetry formatting for Driver Station and FTC Dashboard with mode-aware presentation.
- **Responsibilities**: Render structured sections (system, drive, ball handling, shooting, vision, controls); swap between debug and competition modes; present startup/shutdown summaries.
- **Inputs / Outputs**:
  - *Inputs*: Telemetry object; subsystem references; mode flags (auto-aim, alignment, emergency stop).
  - *Outputs*: Structured telemetry entries; driver guidance; debug metrics.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | Constructors | Bind telemetry reference and display mode | `Telemetry`, optional `TelemetryMode` | Initialized subsystem |
  | `displayStartup(...)` | Presents initial status and control summary | Subsystem refs, auto-aim flag | Telemetry entries |
  | Section display methods (`displaySystemStatus`, `displayDriveStatus`, etc.) | Populate individual telemetry sections | Relevant subsystem data | Telemetry entries |
  | `displayControls(boolean)` | Lists control mappings | Auto-aim flag | Telemetry output |
  | `update()` | Flushes telemetry buffer | — | Display refresh |
  | `displayShutdown()` | Prints shutdown message | — | Telemetry output |
- **Interactions**: Called each loop by OpMode; interacts with all subsystems for data; merges with FTC Dashboard via `MultipleTelemetry`.
- **Data Structures**: Enum `TelemetryMode`; icon strings; format templates; reference to `Telemetry`.

### 5.10 `StatusSubsystem`
- **Purpose**: Provide operator-visible status via servo-controlled RGB light positions.
- **Responsibilities**: Initialize servo; expose methods mapping states to servo positions; track current state for telemetry.
- **Inputs / Outputs**:
  - *Inputs*: Commands from OpMode reflecting alliance, vision lock, readiness, manual mode, errors.
  - *Outputs*: Servo positions (color states); textual status for telemetry.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init(HardwareMap)` | Obtains servo reference and resets to off | `hardwareMap` | `isInitialized` |
  | `setState(LightState)` | Sets LED to enumerated state | Enum value | Servo position set |
  | Convenience methods (`readyToFire`, `targetDetected`, etc.) | Shorthand to set specific states | — | Servo position set |
  | `off()` | Turns LED off | — | Servo position 0 |
  | `getStatusString()` | Returns user-friendly description | — | String |
- **Interactions**: OpMode chooses light state based on mode and vision/shooter status; telemetry reports current state.
- **Data Structures**: Enum `LightState`; constants for servo positions; fields `currentPosition`, `currentState`.

### 5.11 `DataLogger`
- **Purpose**: Unified logging utility that queues subsystem metrics and writes to InfluxDB asynchronously.
- **Responsibilities**: Initialize queue/executor/InfluxDB connection; provide helper methods for telemetry, performance, status, and error logging; handle health checks and reconnection; shut down gracefully.
- **Inputs / Outputs**:
  - *Inputs*: Log requests (measurement name, fields, tags); initialization/shutdown commands.
  - *Outputs*: Data points written to InfluxDB; logging status events; error reports on failure.
- **Key Methods / Functions**:
  | Function | Description | Inputs | Outputs |
  |----------|-------------|--------|---------|
  | `init()` | Sets up queue, executor, InfluxDB connection | — | `isInitialized` flag |
  | `logTelemetry(...)`, `logPerformance(...)`, `logStatus(...)`, `logError(...)`, `logCustom(...)` | Enqueue structured points | Subsystem name, fields, tags | Queue entries |
  | `shutdown()` | Flushes queue, stops executor | — | Logging disabled |
  | Internal helpers (`connectToInfluxDB`, `processLogQueue`, etc.) | Manage connectivity and batching | — | Connection status updates |
- **Interactions**: Called by multiple subsystems and OpMode; writes to external InfluxDB service consumed by Grafana dashboards.
- **Data Structures**: Enums `LogLevel`, `DataType`; queue `logQueue`; executor service; connection flags (`isInitialized`, `isConnected`); configuration constants (URL, credentials, batching).

## 6. Control Logic and Flow

### 6.1 Main Loop Scheduler
The LinearOpMode executes a cooperative loop at approximately 20 Hz. Each iteration processes inputs, propagates decisions to subsystems, then publishes telemetry, keeping the control cycle deterministic.

```pseudo
initializeSubsystems()
waitForStart()
startCameraStreamIfReady()

while opModeIsActive():
    loopStart = currentTime()
    handleControls(gamepad1)
    updateSubsystems()
    updateTelemetryDisplay()
    sleep(max(0, 20 ms - (currentTime() - loopStart)))

cleanup()
```

### 6.2 Driver Input → Actuation Path
```mermaid
flowchart LR
    gp[Gamepad Input] --> ctrl[handleControls]
    ctrl --> auto{Auto aim enabled?}
    auto -->|Yes| vision{Vision target available?}
    vision -->|Yes| align[AlignmentController.calculate]
    align --> driveCmd[drive.drive with correction]
    auto -->|No| driveCmd
    ctrl --> intake[Intake toggle or triggers]
    intake --> intakeSub[Intake & Transfer subsystems]
    ctrl --> shooterAdj[Manual angle / power adjust]
    shooterAdj --> shooterTarget[Outtake target values]
    ctrl --> statusCmd[Alliance switch / LED state]
```

### 6.3 Ballistic Trajectory Solver
When the shooter is not actively firing and a target is visible, the OpMode requests a ballistic solution:

```pseudo
if vision.hasTarget() and !gamepad1.right_bumper:
    canHit = ballistics.calculate(vision.getTargetX(), vision.getTargetY())
    if canHit:
        targetAngle = ballistics.getCalculatedAngle()
        targetVelocity = ballistics.getRequiredVelocity()
    else:
        targetAngle = manualLaunchAngle
        targetVelocity = manualLaunchVelocity
```

Internally the solver:
1. Transforms camera-frame measurements into robot-forward distance using camera tilt.
2. Adds launcher offsets and target elevation to compute absolute geometry.
3. Applies arch boost to angle/velocity and evaluates projectile equations.
4. Clamps results within subsystem limits and exposes `canHitTarget`.

### 6.4 Auto-Alignment PD Logic
If the driver holds the left bumper and an AprilTag is detected, the alignment controller outputs a filtered correction added to the turn axis:

```pseudo
if gamepad1.left_bumper and vision.hasTarget():
    error = vision.getTargetBearing()
    turnCorrection = alignment.calculate(error, true)
else:
    alignment.reset()
    turnCorrection = 0

drive.drive(forward, strafe, turn + turnCorrection / DRIVE_SPEED)
```

The decision path:

```mermaid
flowchart TD
    lb[Left bumper pressed?]
    lb -->|No| reset[Reset alignment]
    reset --> manualTurn[Manual turn only]
    lb -->|Yes| vision{Vision target present?}
    vision -->|No| reset
    vision -->|Yes| error[Compute bearing error]
    error --> calc[alignment.calculate]
    calc --> addTurn[Add correction to turn axis]
    addTurn --> manualTurn
```

### 6.5 Outtake Firing State Machine
The shooter uses a deterministic state machine to manage spin-up and ball feeding, ensuring consistent velocity even during continuous fire.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SPINNING_UP : shouldFire && targetVelocity>0
    SPINNING_UP --> PUSHING : atSpeed || timeout
    PUSHING --> WAITING_AT_PUSH
    WAITING_AT_PUSH --> RETURNING : elapsed >= pushTimeout
    RETURNING --> WAITING_AT_REST
    WAITING_AT_REST --> PUSHING : shouldFire && atSpeed
    WAITING_AT_REST --> SPINNING_UP : shouldFire && !atSpeed
    WAITING_AT_REST --> IDLE : !shouldFire
    SPINNING_UP --> IDLE : !shouldFire
    PUSHING --> IDLE : !shouldFire
```

Pseudocode fragment inside `updateFiring`:

```pseudo
if !shouldFire:
    stopLauncherMotors()
    setPusherRest()
    pusherState = IDLE
else:
    switch pusherState:
        case IDLE:
            startSpinup(targetVelocity)
        case SPINNING_UP:
            if isAtVelocity(targetVelocity) or spinTimedOut():
                extendPusher()
        case PUSHING:
            if timeSincePushStart() >= pushTimeout:
                pusherState = RETURNING
        case RETURNING:
            retractPusher()
            if timeSinceReturnStart() >= restTimeout:
                pusherState = shouldFire ? (isAtVelocity(targetVelocity) ? PUSHING : SPINNING_UP) : IDLE
```

### 6.6 Intake and Transfer Workflow
The intake and conveyor share a toggle but allow manual overrides using analog triggers:

```pseudo
if risingEdge(gamepad1.b):
    intakeConveyorToggle = !intakeConveyorToggle

if intakeConveyorToggle:
    intake.start()
    transfer.forward()
else:
    intake.stop()
    transfer.setPower(gamepad1.right_trigger - gamepad1.left_trigger)
```

### 6.7 Telemetry and Logging Cycle
After hardware updates, the OpMode:
1. Calls telemetry display methods to publish loop timing, drive state, ball handling, shooting parameters, and vision status.
2. Displays control references (auto vs manual) and LED state.
3. Enqueues structured metrics through `DataLogger` for asynchronous persistence to InfluxDB.

### 6.8 Lifecycle Summary
- **Initialization**: Instantiate and configure subsystems, set alliance tag, start camera stream.
- **Active Loop**: Apply control logic described above each frame.
- **Cleanup**: Halt motors/servos, shut down logging, close vision portal, display shutdown message.

## 7. Vision and Sensing
- **AprilTag Pipeline**: VisionPortal with `AprilTagProcessor`, tuned intrinsics, manual exposure/gain/focus adjustments; decimation for speed; supports alliance-specific tag filtering.
- **Data Products**: Range, bearing, elevation, yaw, and positional offsets; used by alignment for heading correction and ballistics for distance/elevation inputs.
- **Other Sensors**: Motor encoders (drive odometry checks, flywheel RPM). No IMU or distance sensor integration currently present.

## 8. Control Algorithms
- **Alignment PD**: Tunable gains (`kp=0.008`, `kd=0.035`), deadband ±3.5°, tolerance ±4°, derivative filtering (`alpha=0.7`), acceleration limiting, minimum power threshold to overcome friction; logs metrics for tuning.
- **Flywheel Velocity**: REV motor PIDF coefficients adjustable via dashboard (`LEFT_VELOCITY_KP=0.2`, etc.), readiness threshold at 95 % of target RPM, velocity calibration factor (1.8) to account for slip.
- **Projectile Solver**: Calculates required launch angle and velocity from target geometry, adds configurable arch boost (15°) to clear obstacles, clamps to servo and velocity limits.
- **Pusher State Machine**: `SPINNING_UP → PUSHING → WAITING → RETURNING` with computed timeouts using servo RPM and range; ensures consistent feed timing.

### 8.1 PD Alignment Overview
- **Activation gating**: `calculate()` returns `0` until the controller is initialized and a target has been seen for enough consecutive frames, using `updateTargetDetectionStatus()` to debounce brief vision dropouts.
```184:209:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AlignmentController.java
updateTargetDetectionStatus(aprilTagDetected);
// If no target detected, reset and return zero correction
if (!targetDetected) {
    isActive = false;
    return 0.0;
}
// ... existing code ...
if (Math.abs(bearingError) <= PARAMS.deadband) {
    lastError = bearingError;
    lastUpdateTime = currentTime;
    lastTurnCorrection = 0.0;
    if (Math.abs(bearingError) <= PARAMS.tolerance) {
        consecutiveAlignedFrames++;
    }
    return 0.0;
}
```
- **Proportional term (`P`)**: scales the present heading error with `kp`, giving an immediate corrective torque that grows linearly with deviation.
```228:233:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AlignmentController.java
double pTerm = PARAMS.kp * bearingError;
double dTerm = PARAMS.kd * derivative;
double rawCorrection = pTerm + dTerm;
```
- **Derivative term (`D`)**: estimates how quickly the error is changing to damp the motion. The controller measures the error delta over the loop time, filters it with an exponential moving average (`derivativeFilterAlpha`), then multiplies by `kd`.
```213:226:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AlignmentController.java
double deltaTime = (currentTime - lastUpdateTime) / 1e9;
// ... existing code ...
double rawDerivative = (bearingError - lastError) / deltaTime;
filteredDerivative = (PARAMS.derivativeFilterAlpha * rawDerivative) +
        ((1.0 - PARAMS.derivativeFilterAlpha) * filteredDerivative);
derivative = filteredDerivative;
```
- **Output shaping**: the PD sum is first clipped to `±maxTurnPower`, then passed through an acceleration limiter that caps how fast the command can change based on `maxAcceleration` and loop time.
```233:247:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AlignmentController.java
rawCorrection = Range.clip(rawCorrection, -PARAMS.maxTurnPower, PARAMS.maxTurnPower);
if (lastUpdateTime != 0 && deltaTime >= PARAMS.minDeltaTime && deltaTime <= PARAMS.maxDeltaTime) {
    double maxDelta = PARAMS.maxAcceleration * deltaTime;
    turnCorrection = Range.clip(
            rawCorrection,
            lastTurnCorrection - maxDelta,
            lastTurnCorrection + maxDelta);
}
```
- **Static friction compensation**: once the acceleration limit is applied, very small magnitudes are bumped up to `minTurnPower` to ensure the drivetrain actually starts turning.
```249:252:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AlignmentController.java
if (Math.abs(turnCorrection) > 0 && Math.abs(turnCorrection) < PARAMS.minTurnPower) {
    turnCorrection = Math.copySign(PARAMS.minTurnPower, turnCorrection);
}
```
- **State bookkeeping**: after each loop the controller stores the latest error, timestamp, and issued correction and logs diagnostics for FTC Dashboard tuning and telemetry.
```254:265:TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/AlignmentController.java
lastError = bearingError;
lastUpdateTime = currentTime;
lastTurnCorrection = turnCorrection;
consecutiveAlignedFrames = 0;
logPDControllerData(bearingError, derivative, pTerm, dTerm, rawCorrection, turnCorrection, deltaTime);
```

Together these steps yield a PD controller tailored for vision-based alignment: proportional action pulls the robot toward the tag, derivative damping brakes overshoot, while detection gating, deadband/tolerance windows, acceleration limiting, and minimum power thresholds keep the motion smooth, stable, and robust to sensor noise.

## 9. Configuration and Parameters
- **Dashboard-Tunable Sets**:
  - Shooter (`OuttakeSubsystem.Params`): `LEFT/RIGHT_VELOCITY_KP/KI/KD/KF`, `MOTOR_MAX_RPM`, `MIN/MAX_LAUNCHER_POWER`, `SERVO_MIN/MAX_ANGLE_POSITION`, `LAUNCHER_RAMP_ANGLE_DEGREES`, `PUSHER_*` timing constants.
  - Alignment (`AlignmentController.Params`): `kp`, `kd`, `deadband`, `tolerance`, `maxTurnPower`, `minTurnPower`, `maxAcceleration`, `derivativeFilterAlpha`, detection frame thresholds.
  - Ballistics (`BallisticCalculator` static fields): `GRAVITY`, `APRIL_TAG_HEIGHT_ABOVE_GROUND`, `TARGET_HEIGHT_OFFSET`, `ARCH_BOOST_DEGREES`, `POWER_BOOST_PER_ARCH_DEGREE`.
  - Vision (`VisionSubsystem.Params`): `CAMERA_WIDTH/HEIGHT`, `EXPOSURE_MS`, `GAIN`, `FOCUS_LENGTH`, `LENS_INTRINSIC_*`, `DECIMATION`, desired tag ID.
- **Hardware Mapping**: Motor/servo names (`frontLeft`, `frontRight`, `backLeft`, `backRight`, `intakeServo`, `conveyorServo`, `leftLauncher`, `rightLauncher`, etc.) are defined as public static strings in each subsystem.

### 9.1 Tuning Pathways
- **FTC Dashboard (`@Config`)**:
  - Accessible via browser when robot and dashboard are connected.
  - Update any field in `OuttakeSubsystem.Params`, `AlignmentController.Params`, or `VisionSubsystem.Params`; changes take effect immediately at runtime.
  - Remember to copy tuned values back into source code for persistence between runs.
- **Code-Level Constants**:
  - Camera/ballistics constants reside as static fields; adjust in code and re-deploy when permanent changes desired.
  - Servo/motor hardware names and directions defined in subsystem classes; edit in code if wiring changes occur.
- **Gamepad Controls (Runtime)**:
  - Manual shooter angle/power adjusted via D-pad inputs when auto-aim disabled; values stored in `manualLaunchAngle`/`manualLauncherPower` for current session.
  - Alliance tag selection toggled in-op using Start/Options; stored in-memory booleans.
- **External Tools**:
  - PID tuning dashboards in Grafana (fed by InfluxDB) help refine controller gains; apply new values either through Dashboard or code after analysis.
- **Verification**:
  - Telemetry sections display current parameter values (e.g., shooter angle, velocity; alignment tolerance/deadband) to confirm tuning impact in real time.

## 10. Data Design

### 10.1 Data Models and Schemas
- **Subsystem Configuration Classes**:
  - `OuttakeSubsystem.Params`: Contains shooter PIDF gains, servo min/max positions, ramp geometry, pusher servo timing. Annotated with `@Config`, exposing fields to FTC Dashboard.
  - `AlignmentController.Params`: Stores PD gains, deadband/tolerance, min/max turn power, acceleration limits, derivative filter constant, detection thresholds; `@Config` enables live tuning.
  - `VisionSubsystem.Params`: Defines camera resolution, exposure/gain/focus settings, lens intrinsics, decimation, desired tag ID.
  - `BallisticCalculator` static fields: Gravity constant, height offsets, arch boost degrees, power boost factor.
- **Status Enumerations**:
  - `StatusSubsystem.LightState`: Enumerates LED states mapped to servo positions (OFF, TARGET_DETECTED, READY_TO_FIRE, ERROR, MANUAL_MODE, RED_ALLIANCE, BLUE_ALLIANCE).
  - `OuttakeSubsystem.PusherState`: Defines firing state machine phases (IDLE, SPINNING_UP, PUSHING, WAITING_AT_PUSH, RETURNING, WAITING_AT_REST).
- **OpMode State Variables**: Boolean toggles (`autoAimEnabled`, `intakeConveyorToggle`, `emergencyStop`, `isRedAlliance`), manual adjustments (`manualLaunchAngle`, `manualLauncherPower`), latched shooter targets, button edge flags (`prevA`, `prevB`, etc.), loop timing fields.
- **Ballistic Results Cache**: `BallisticCalculator` keeps computed angle, velocity, target distance/elevation, numerator/denominator for telemetry.
- **Telemetry Formatting**: Structured as key/value pairs via FTC `Telemetry`; sections grouped for system status, drive, ball handling, shooter, vision, controls.
- **Logging Schema (InfluxDB)**:
  - Measurements: e.g., `drive_telemetry`, `alignment_status`, `alignment_performance`.
  - Tags: subsystem name, status flags (e.g., `status`=MOVING), log level, data type.
  - Fields: Numeric metrics (motor powers, encoder ticks, error magnitudes), booleans (is_moving), strings (status text), timestamp field.

### 10.2 Persistent Data Strategy
- **InfluxDB Time-Series Storage**:
  - `DataLogger` connects to an external InfluxDB instance (`ftc_robot_data` database). It enqueues log points and flushes them asynchronously.
  - Points include measurement, tags, and fields with millisecond timestamps. Batch flushing (up to 50 entries per second) minimizes overhead.
  - Periodic health checks validate connectivity; failure triggers reconnection attempts. Grafana dashboards consume this persisted data for analysis.
- **FTC Dashboard Configuration Persistence**:
  - Values changed via Dashboard are stored in static fields during runtime. They persist for the session but require manual code updates for long-term retention.
- **In-Memory Operational State**:
  - OpMode mode flags, shooter latches, and sensor readings reside in memory only; no on-robot file serialization is used.
  - Upon stop, subsystems reset to default states, and logging threads shut down via `DataLogger.shutdown()`.
- **Telemetry Snapshots**:
  - Driver Station and Dashboard telemetry is transient but reflects real-time state aligned with persistent logs.

## 10. Error Handling, Safety, and Recovery

### 10.1 Runtime Guards and Exception Handling
- Subsystem `init` methods wrap hardware lookups in try/catch blocks; failures mark the subsystem as uninitialized, preventing subsequent commands.
- All control methods verify `isInitialized` and non-null hardware references before acting.
- Alignment controller resets and returns zero correction when AprilTag data is unavailable, preventing stale input from affecting drive control.
- Shooter state machine automatically returns to `IDLE`, stops flywheels, and re-centers the pusher whenever firing commands cease or velocity targets collapse.

### 10.2 Safety Cutoffs
- Gamepad `Y` toggles an emergency stop flag; when active, `updateSubsystems()` halts intake, transfer, and shooter subsystems and commands `StatusSubsystem.error()`.
- Drive motors use BRAKE zero-power behavior; shooter velocity targets are clipped within safe RPM ranges and set to zero when commanded velocity ≤ 0.
- Angle servo and pusher servo positions are clipped between defined min/max limits to avoid mechanical over-travel.
- Alignment controller enforces deadband, tolerance, and acceleration limits to reduce aggressive corrections.

### 10.3 Fallback Behaviors
- When auto-aim is enabled but `BallisticCalculator` cannot produce a valid solution, the system reverts to manual shooter angle/power.
- Loss of AprilTag detection disables auto-alignment and reverts LED status to alliance/manual indicators.
- Intake and transfer default to stopped if hardware is uninitialized or emergency stop is engaged.
- Camera streaming only starts after VisionPortal enters `STREAMING`; if initialization fails, the TeleOp continues without vision.

### 10.4 Logging and Operator Alerts
- `DataLogger` captures subsystem warnings, alignment metrics, and error events for post-match review.
- Telemetry surfaces emergency stop state, target detection, loop timing, and shooter readiness so drivers can react quickly.
- Status LED colors provide immediate visual cues for readiness, manual mode, or faults, supplementing telemetry when displays are busy.

## 11. Telemetry, Logging, and Monitoring

### 11.1 Telemetry Output
- `TelemetrySubsystem` organizes data into sections for system status, drive, ball handling, shooting, vision, and control references.
- `MultipleTelemetry` mirrors output to both the Driver Station app and FTC Dashboard. Debug mode shows full detail, while competition mode condenses to essentials such as alignment bearing and shooter readiness.

### 11.2 Visualization and Indicators
- FTC Dashboard presents numeric telemetry, camera streaming, and start/shutdown notices.
- Grafana dashboards (fed by InfluxDB) offer historical plots for alignment error, drive power, loop timing, shooter RPM, etc., aiding tuning sessions.
- `StatusSubsystem` LED colors indicate shooter readiness (green), target detection (yellow), manual mode (purple), fault/emergency stop (orange), and alliance selection (red/blue).

### 11.3 Logging Pipeline
- `DataLogger` batches telemetry into InfluxDB measurements such as `drive_telemetry`, `alignment_status`, and `alignment_performance`, tagging each point with subsystem, data type, and status flags.
- The logging executor performs periodic health checks and retries connections without stalling the control loop thanks to the blocking queue.

### 11.4 Monitoring Workflow
- During practice, engineers correlate driver actions with Grafana traces to refine controller gains and mechanical tune-ups.
- Drivers rely on live telemetry and LED feedback to decide between auto/manual modes, confirm ready-to-fire status, and react to emergency-stop events.

## 12. Concurrency and Timing

- **LinearOpMode Loop**: `SimpleIntegratedTeleOpMode` runs on the main FTC event loop thread. The loop records start/end times using `System.nanoTime` and sleeps up to 20 ms to target ~50 Hz update rate. No additional synchronization is needed because all subsystem calls occur sequentially on this thread.
- **Background Logging Thread**: `DataLogger` creates a single-threaded executor that asynchronously drains a `LinkedBlockingQueue<Point>` and writes batches of up to 50 points to InfluxDB every 100 ms. Queue operations are thread-safe via the blocking queue; the main loop simply enqueues data without waiting for I/O.
- **Camera Configuration Waits**: During `VisionSubsystem.init`, the thread waits for VisionPortal to reach `STREAMING` state before applying exposure/focus settings, using `Thread.sleep(20)` polling. This occurs prior to starting the main loop, avoiding runtime blocking.
- **Timing Constraints**:
  - Drive/shot updates assume a ≤20 ms control period; telemetry reports the loop interval for quick detection of overruns.
  - Shooter state machine relies on `System.currentTimeMillis()` to manage servo dwell times, ensuring consistent cycle durations even with slight loop jitter.
  - `DataLogger` health checks run every 10 s inside the executor thread to verify connection status without impacting control loop timing.
- **Synchronization**:
  - Shared flags (e.g., mode toggles, latched targets) are accessed only from the main loop thread. No explicit locks are required.
  - Logging queue provides inherent synchronization between producer (main loop) and consumer (executor thread).
  - Emergency stop state is checked each loop before invoking subsystem methods, guaranteeing prompt cutoff without additional signaling.

## 13. Maintainability and Extensibility
- **Modularity**: Each subsystem encapsulates a single hardware responsibility with consistent `init`, control, and query methods. Supporting utilities (`AlignmentController`, `BallisticCalculator`, `DataLogger`) isolate algorithmic concerns from hardware access. This separation allows changes to one subsystem without impacting others.
- **Abstraction Layers**:
  - *OpMode Layer*: `SimpleIntegratedTeleOpMode` orchestrates subsystem interactions, keeping gamepad handling and overall workflow centralized.
  - *Subsystem Layer*: Hardware-specific logic resides in dedicated classes, hiding FTC hardware APIs behind simpler method calls (`drive`, `start`, `setAngle`, etc.).
  - *Services*: Utility classes (alignment, ballistics, telemetry, logging) operate on abstracted data rather than direct hardware, improving reuse across OpModes.
- **Code Conventions**:
  - Hardware names and configuration parameters defined as `public static final` constants at the top of each subsystem.
  - Method names follow verb-based style (e.g., `start`, `stop`, `reset`, `update`), and getters prefixed with `get`/`is`.
  - Extensive Javadoc-style comments explain subsystem responsibilities, usage, and tuning tips.
  - `@Config` usage exposes tunables consistently across modules, and enumerations represent fixed state sets (LED states, shooter states).
- **Extensibility Hooks**:
  - Telemetry subsystem supports debug vs competition modes, enabling incremental addition/removal of telemetry items.
  - `DataLogger` offers generic `logTelemetry`, `logPerformance`, `logCustom` methods, simplifying new metric pipelines.
  - Alignment controller and ballistics maintain clear interfaces for reuse in autonomous modes; adding new sensors (IMU, distance) can feed into existing structures.
  - Vision subsystem’s `setDesiredTagId` and parameter class allow expanding to additional tags or pipelines with minimal change.
- **Refactor Opportunities**: Transitioning to a command-based or event-driven architecture would further separate behavior from hardware; as-is, modular subsystems and utilities provide a solid foundation for incremental improvements.

## 14. Security Considerations

- **Authentication & Data Privacy**:
  - FTC Dashboard access is restricted to devices on the robot controller Wi-Fi network; ensure WPA2 credentials remain team-only.
  - InfluxDB endpoint is configured with credentials (`admin/admin123`) for development. In competition environments, use secure passwords, isolate the logging network, or disable logging when external network exposure is not allowed.
  - Logging data primarily contains performance metrics—no personal data is stored.
- **Secure Communications**:
  - Telemetry and control operate over standard FTC DS ↔ Robot Wi-Fi link; no additional encryption provided beyond network security.
  - Dashboard HTTP traffic is unencrypted; avoid exposing outside controlled practice environments unless tunneled over secure channels.
- **Operational Practices**:
  - Coordinate with event staff before enabling telemetry/logging networks; ensure auxiliary Wi-Fi devices comply with competition rules.
  - Verify that the InfluxDB logging network is isolated from field infrastructure or disabled when required.
  - Rotate dashboard and InfluxDB credentials periodically and restrict access to trusted devices.
  - Validate all `@Config` adjustments in a safe environment; large PID/P term changes can cause aggressive actuation if unchecked.
  - Reference Section 10 for detailed runtime safety mechanisms and emergency cutoffs.

## 15. Example Operation Flow
**TeleOp Auto-Aim Firing**
1. Driver holds left bumper; AprilTag detection succeeds → `AlignmentController.calculate` returns PD turn correction → `DriveSubsystem.drive` maintains heading.
2. `BallisticCalculator.calculate` converts target pose to launch angle/velocity; `OuttakeSubsystem` stores results.
3. Driver holds right bumper → shooter spins to target speed, pusher cycles to feed; LED turns green to indicate readiness.
4. Releasing bumper resets latch and returns shooter to idle; LED reverts to alliance/manual state.

**Interaction Diagram**
```
Driver Controls → SimpleIntegratedTeleOpMode.handleControls
  ↘ VisionSubsystem.hasTarget()
     ↘ AlignmentController.calculate() → DriveSubsystem.drive()
  ↘ BallisticCalculator.calculate() ← VisionSubsystem.getTargetX/Y
  ↘ OuttakeSubsystem.updateFiring(latchedVelocity)
TelemetrySubsystem.display* → Driver Station / Dashboard
StatusSubsystem.[ready/manual/alliance]()
```

## 16. Testing and Validation

### 16.1 Unit Testing
- **Frameworks**: FTC SDK does not support traditional JUnit execution on-robot; testing relies on offline Java simulations or targeted validation routines within OpModes.
- **Key Test Cases**:
  - `AlignmentController`: Validate PD controller output given known error sequences; confirm deadband, acceleration limiting, and derivative filtering behave as expected.
  - `BallisticCalculator`: Feed representative distances/elevations and assert reachability flag, angle limits, velocity bounds.
  - `OuttakeSubsystem` conversions: Verify RPM ↔ velocity conversions, servo mapping for min/max angle.
  - `StatusSubsystem.LightState`: Ensure enum mapping to servo positions matches expected colors.
- **Approach**: Incorporate small harness methods or console output tests during development, run on Control Hub in INIT mode while observing telemetry/logs.

### 16.2 Integration Testing
- **Subsystem Bring-Up**: Initialize individual hardware modules with dedicated OpModes (e.g., drive-only, intake-only) to confirm wiring, direction, and telemetry accuracy.
- **Combined TeleOp Dry Runs**: Execute `SimpleIntegratedTeleOpMode` on practice field; exercise automation toggles, alignment, firing sequences, and emergency stop under various ball supply conditions.
- **Logging Pipeline Check**: Run TeleOp while monitoring InfluxDB/Grafana dashboards to verify metrics ingestion and tagging.
- **Vision Alignment Test**: Position AprilTag targets at varying distances/angles to validate combined Vision → Ballistics → Alignment flow and to tune constants.

### 16.3 Simulation / Emulation
- **Controller Simulators**: Use provided concept HTML tools (`Interactive_Projectile_Simulator`, `PD_Tuning_Simulator`) to approximate ballistic and PD responses before on-robot tuning.
- **Driver Practice**: FTC Dashboard’s camera stream offers remote observation; teams may pair with practice rigs that replicate field geometry for repeatable testing.
- **Limited Hardware Simulation**: No full robot simulator is used; emphasis is on hardware-in-the-loop testing on practice chassis.

### 16.4 Acceptance Criteria
- **Drive Performance**: Robot must respond smoothly to driver inputs, maintain headings within alignment tolerance when auto-align enabled, and halt safely on emergency stop.
- **Shooting Accuracy**: When target visible and auto-aim engaged, shots should land within scoring zone across expected field distances using computed trajectory; manual mode must allow driver to adjust and score at close ranges.
- **Reliability**: TeleOp loop maintains ~50 Hz without missed commands; logging and telemetry remain responsive; vision detection recovers gracefully after intermittent loss.
- **Safety Signals**: LED indicators accurately reflect alliance, readiness, manual/error states; emergency stop reliably disables mechanisms.
- **Data Validity**: InfluxDB records expected metrics with correct tagging; dashboard displays remain consistent with subsystem states.

## 17. Performance and Optimization
- **Loop Frequency**: Target control loop of 20 ms (50 Hz). Telemetry reports `loopInterval`; drivers monitor for spikes indicating excessive processing or blocking calls.
- **Alignment Controller**: Gains tuned to balance responsiveness and stability while respecting `maxAcceleration` and `maxTurnPower` to avoid motor saturation.
- **Shooter Spin-Up**: PIDF coefficients configured to reach target RPM within `SPINUP_TIMEOUT_MS` (2 s) while minimizing overshoot; pusher timing calculates servo travel plus safety margin to prevent jamming.
- **Ballistic Solver**: Physics calculations executed only when vision has target and shooter not firing, reducing CPU load and avoiding vibration-induced noise.
- **Logging Efficiency**: `DataLogger` batches telemetry to reduce network usage; queue ensures main loop remains non-blocking even if database temporarily unavailable.
- **Caching / Reuse**: Vision parameters and ballistic constants stored statically to avoid repeated computation; `latchedTargetVelocity`/`latchedTargetAngle` prevent mid-burst recalculations.
- **Memory Footprint**: Subsystems keep lightweight state (primitive fields, small enums); no dynamic collections in main loop to limit GC pressure.
- **Tuning Process**: Grafana dashboards display RPM vs target, alignment error, and loop timing for optimization; adjustments applied via FTC Dashboard and verified on-field.

## 18. Known Issues and Limitations
- **Monolithic TeleOp**: Control logic resides largely in a single OpMode class, complicating reuse and unit testing. Transitioning to a command/state framework is noted as future work.
- **Limited Sensor Suite**: System relies on AprilTag vision and motor encoders; lacks IMU integration for field-centric drive or odometry improvements, and no distance sensors for obstacle detection.
- **Ballistic Assumptions**: Launch trajectory calculations depend on static target height offsets and camera calibration; deviations in field setup or ball characteristics may require manual compensation.
- **Vision Robustness**: AprilTag detection requires good lighting and unobstructed view; no fallback pipeline (e.g., color detection) is provided if tags are unavailable.
- **Configuration Persistence**: `@Config` tuning changes do not persist automatically; teams must manually copy tuned values into source to retain across deployments.
- **Logging Dependency**: InfluxDB connection details are hard-coded. If the logging server is unreachable, data is dropped (though buffered) until connection restored; more dynamic configuration would improve resiliency.
- **Testing Coverage**: Formal automated unit tests are limited; validation depends on manual routines and telemetry observation.
- **Network Security**: FTC Dashboard and InfluxDB operate on unsecured HTTP within the robot network; acceptable for practice but not hardened for public networks.

## 19. Future Enhancements
- **Command-Based Architecture**: Refactor OpMode to use a command scheduler or state-machine framework, enabling better reuse across autonomous and teleop modes and simplifying unit testing.
- **Localization & Autonomy**: Integrate Road Runner trajectory planning and IMU-based field-centric control; extend ballistic solver to incorporate real-time pose estimation.
- **Sensor Expansion**: Add distance sensors or vision alternatives for fallback targeting; incorporate flywheel velocity sensors (e.g., encoders on shooter wheels) for closed-loop accuracy.
- **Configuration Management**: Move hardware mappings and tuned constants into centralized config files or a build-time profile to reduce duplication and ensure persistence.
- **Robust Logging**: Allow runtime configuration of InfluxDB endpoint, add local buffering to persist logs offline, and support toggling logging through dashboard commands.
- **Safety Interlocks**: Implement automatic firing lockouts when certain conditions fail (no vision, low battery, motor overcurrent) and add watchdog monitoring for servo/motor stalls.
- **Documentation & Tooling**: Create formal calibration guides, automated checklists for match setup, and scripted validation OpModes for quick hardware verification.

## 20. Appendices

### 20.1 Class and Module Overview
```mermaid
classDiagram
    class SimpleIntegratedTeleOpMode {
        -VisionSubsystem vision
        -IntakeSubsystem intake
        -TransferSubsystem transfer
        -OuttakeSubsystem outtake
        -StatusSubsystem status
        -DriveSubsystem drive
        -TelemetrySubsystem telemetryDisplay
        -BallisticCalculator ballistics
        -AlignmentController alignment
        +runOpMode()
    }
    SimpleIntegratedTeleOpMode --> VisionSubsystem
    SimpleIntegratedTeleOpMode --> IntakeSubsystem
    SimpleIntegratedTeleOpMode --> TransferSubsystem
    SimpleIntegratedTeleOpMode --> OuttakeSubsystem
    SimpleIntegratedTeleOpMode --> StatusSubsystem
    SimpleIntegratedTeleOpMode --> DriveSubsystem
    SimpleIntegratedTeleOpMode --> TelemetrySubsystem
    SimpleIntegratedTeleOpMode --> BallisticCalculator
    SimpleIntegratedTeleOpMode --> AlignmentController
    TelemetrySubsystem --> DataLogger
    OuttakeSubsystem --> DataLogger
    DriveSubsystem --> DataLogger
    AlignmentController --> DataLogger
    VisionSubsystem --> BallisticCalculator
```

### 20.2 Key API Reference
- `DriveSubsystem.drive(double forward, double strafe, double turn)`
- `IntakeSubsystem.start()/stop()/reverse()`
- `TransferSubsystem.forward()/reverse()/setPower(double)`
- `OuttakeSubsystem.setAngle(double)`, `setVelocity(double)`, `updateFiring(boolean, double)`
- `AlignmentController.calculate(double error, boolean targetDetected)`
- `BallisticCalculator.calculate(double cameraX, double cameraY)`
- `TelemetrySubsystem.displaySystemStatus(...)`, `displayDriveStatus(...)`, `displayBallHandling(...)`, `update()`
- `DataLogger.logTelemetry(...)`, `logPerformance(...)`, `logCustom(...)`, `shutdown()`

### 20.3 Sample Telemetry Output (Debug Mode)
```
═══ SYSTEM STATUS ═══
⏱️ Loop Time: 20 ms (50.0 Hz)
🚗 Drive Mode: Manual Control
Drive Speed: 80%
🎯 Auto-Align: ACTIVE (AUTO) - PD Correcting
  Bearing Error: 2.1° ↻
═══ BALL HANDLING ═══
📥 Intake (B-Toggle): RUNNING (100%)
🔄 Transfer (B-Toggle): FORWARD (100%)
🚀 Launcher: READY (75.3 in/s)
  Left Motor: 4300 RPM (45.6 in/s) ✓
  Right Motor: 4250 RPM (45.1 in/s) ✓
  Target: 4500 RPM (47.8 in/s)
═══ APRILTAG DETECTION ═══
🎯 AprilTag: ID 20 - BlueStack
  Range: 82.5 inches
  Bearing: 2.1°
  Elevation: 15.0°
🎯 AprilTag Alliance: BLUE (Tag 20)
```

### 20.4 Example Log Entry (InfluxDB)
```
Measurement: drive_telemetry
Tags:
  subsystem = DriveSubsystem
  status = MOVING
  data_type = TELEMETRY
Fields:
  forward_input = 0.65
  strafe_input = -0.10
  turn_input = 0.05
  front_left_power = 0.50
  front_right_power = 0.80
  back_left_power = 0.45
  back_right_power = 0.75
  front_left_position = 12345
  is_moving = true
Timestamp: 1700000123456 ms
```

### 20.5 Calibration Data Snapshot
- **Shooter PIDF**:
  - Left: `Kp=0.20`, `Ki=0.001`, `Kd=0.0`, `Kf=13.0`
  - Right: `Kp=0.20`, `Ki=0.001`, `Kd=0.0`, `Kf=12.8`
- **Alignment Controller**: `kp=0.008`, `kd=0.035`, `deadband=3.5°`, `tolerance=4.0°`, `maxAcceleration=2.0`, `maxTurnPower=0.25`
- **Ballistics**: `GRAVITY=386.4 in/s²`, `ARCH_BOOST_DEGREES=15°`, `POWER_BOOST_PER_ARCH_DEGREE=0.01`
- **Servo Positions**:
  - Hood: `SERVO_MIN_ANGLE_POSITION=1.0`, `SERVO_MAX_ANGLE_POSITION=0.0`
  - Pusher: `PUSHER_REST_POSITION=0.8`, `PUSHER_PUSH_POSITION=0.3`
- **LED States** (servo positions):
  - Ready to Fire (Green): `0.5`
  - Target Detected (Yellow): `0.36`
  - Error (Orange): `0.3`
  - Manual Mode (Purple): `0.72`

