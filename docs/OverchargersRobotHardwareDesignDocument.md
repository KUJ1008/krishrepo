# Overchargers Robot Hardware Design Document

Project: FTC Team 26886 – The Overchargers
Season: 2025 Decode
Revision: 1.0

> Companion to `Overchargers Robot Software Design Document`. See that document for software architecture, control algorithms, and telemetry/logging flows.

## 1. Introduction

### 1.1 Purpose
This document defines the hardware architecture, mechanical design, electrical systems, and maintenance standards for the Overchargers FTC robot. It provides a shared reference for builders, mentors, software developers, and inspectors to ensure consistency across design, fabrication, testing, and operation.

### 1.2 Scope
- In scope: drivetrain, intake, transfer, launcher, sensor suite, control electronics, wiring, pneumatics (if any), structural layout, service procedures, bill of materials.
- Out of scope: autonomous path design, detailed software logic (covered in the software design doc), field deployment checklists, non-robot infrastructure (practice field, logging servers).

### 1.3 Related Documentation
- `docs/OverchargersRobotSoftwareDesignDocument.md`
- Robot assembly CAD (Onshape: `Overchargers Decode 2025` workspace)
- REV Control Hub & Expansion Hub user guides
- VisionPortal camera mounting template
- Wiring spreadsheet (Google Sheets: `Overchargers 2025 Wiring`)

### 1.4 Definitions & Abbreviations
- **REV Hub** – REV Control Hub or Expansion Hub.
- **HD Hex** – REV HD Hex motor with built-in encoder.
- **DcMotorEx** – REV high-RPM motor used for flywheels.
- **CR Servo** – Continuous rotation servo.
- **Mecanum** – Omnidirectional wheel using angled rollers.

## 2. System Overview

The robot is built around a slides-based chassis optimized for rapid cycle scoring. A GoBILDA mecanum drivetrain provides holonomic motion. Game elements enter through a front intake, travel via a vertical transfer elevator, and launch through a dual flywheel outtake assembly with an adjustable hood and servo pusher. Vision sensing is handled by an HD USB webcam mounted above the shooter. Control electronics are centralized on a REV Control Hub with an auxiliary Expansion Hub for power distribution. A servo-driven RGB light communicates subsystem status to the drive team.

High-level subsystem map:

```mermaid
graph TD
    chassis[Chassis & Frame]
    drivetrain[Mecanum Drivetrain]
    intake[Intake Assembly]
    transfer[Transfer Conveyor]
    launcher[Dual Flywheel Launcher]
    hood[Adjustable Hood & Pusher]
    vision[Vision Camera Mount]
    electronics[REV Hubs & Power Distribution]
    lighting[Status LED Servo]

    chassis --> drivetrain
    chassis --> intake
    chassis --> transfer
    chassis --> launcher
    launcher --> hood
    chassis --> vision
    chassis --> electronics
    electronics --> lighting
```

## 3. Mechanical Architecture

### 3.1 Chassis
- **Frame**: 15 mm GoBILDA aluminum channels arranged in a rectangular base (approx. 18" × 18") with cross bracing for torsional rigidity.
- **Mounting Plates**: Laser-cut polycarbonate top plate provides mounting for electronics, launcher, and transfer guides.
- **Center of Gravity Management**: Launcher mass is centered laterally; battery and Control Hub sit low to stabilize during shooting.

### 3.2 Drivetrain
- **Wheel Configuration**: Four 96 mm GoBILDA mecanum wheels.
- **Drive Motors**: REV HD Hex motors (20:1 ratio) with built-in encoders.
- **Gear Ratio**: Direct drive via goBILDA 1:1 hubs; no external gearing.
- **Bearings & Supports**: Dual bearing blocks per axle to reduce wobble.
- **Encoders**: Integrated motor encoders wired to Control Hub for odometry and velocity monitoring.
- **Bumper Clearance**: Front/rear frame rails trimmed to maximize strafe range while remaining FTC-legal dimensions.

### 3.3 Intake Assembly
- **Collection Method**: Front roller intake with compliant 2" green intake wheels mounted on a 15 mm shaft.
- **Actuation**: REV Core Hex CR servo powers the roller via GT2 belt reduction (3:1) for torque.
- **Articulation**: Fixed-angle intake optimized for floor pickup; polycarbonate side panels funnel game elements toward the conveyor.
- **Guide Features**: TPU tongue and top roller ensure smooth handoff to transfer elevator.

### 3.4 Transfer Conveyor
- **Mechanism**: Vertical continuous belt (polycord loop) driven by a REV Core Hex CR servo.
- **Rollers**: 3D-printed drum at base and idler at top, with fluted profile for ball traction.
- **Containment**: Polycarbonate channel keeps elements aligned; optical access for camera maintained.
- **Sensors**: Optional beam-break mount available but not populated this season.

### 3.5 Launcher (Outtake)
- **Flywheel Motors**: Dual REV Brushless (outrunner) motors run via Expansion Hub motor ports with encoder feedback.
- **Flywheels**: 4" custom-machined aluminum wheels with silicone grip bands; wheels mounted on 8 mm shafts with high-speed bearings.
- **Gear Ratio**: 1:1 direct drive; maximum RPM ~5000.
- **Alignment**: Fixed horizontal spacing with adjustable shims to tune compression; set to 0.375" nominal gap relative to ball diameter.
- **Shielding**: Polycarbonate guard encloses flywheels for safety and to maintain consistent airflow around projectiles.

### 3.6 Adjustable Hood & Pusher
- **Hood Servo**: REV Smart Servo controlling a pivot arm for launch angle (range 25°–45° relative to horizontal).
- **Angle Feedback**: Mechanical stop bracket ensures servo does not exceed safe travel.
- **Pusher Servo**: REV Smart Servo with custom linkage to push game elements into the flywheels; return spring assists retraction.
- **Timing**: Servo horns sized to achieve 0.3 s push cycle per software spec.

### 3.7 Vision Mount
- **Camera**: Logitech C920 HD USB webcam (VisionPortal compatible).
- **Mounting**: Adjustable tilt bracket above launcher, aligned with projectile centerline.
- **Cable Management**: USB cable routed through cable chain to Control Hub USB port; strain relief clip prevents unplugging.

### 3.8 Status Lighting
- **Implementation**: Servo-driven RGB light bar mechanism; servo sets distinct positions corresponding to color states.
- **Location**: Mounted near driver-facing rear panel, visible from driver station.

## 4. Electrical & Control System

### 4.1 Power Distribution
- **Battery**: REV 12V 3Ah LiPo (standard FTC battery) mounted in a quick-release tray near centerline.
- **Main Switch**: REV XT30-compatible switch accessible on left side.
- **Hubs**: Primary REV Control Hub (ports 0–3 used for drive), auxiliary Expansion Hub for shooter motors and auxiliary servos.
- **Capacitors**: REV power distribution capacitor installed across Expansion Hub supply.

### 4.2 Wiring Layout
- **Motor Ports**:
  - Control Hub: Ports 0–3 – `frontLeft`, `frontRight`, `backLeft`, `backRight`.
  - Expansion Hub: Ports 0–1 – `leftLauncher`, `rightLauncher`.
- **Servo Ports**:
  - Control Hub: `intakeServo`, `conveyorServo`, `statusServo`.
  - Expansion Hub: `angleServo`, `pusherServo`.
- **I²C / Sensor Ports**: Reserved for future IMU or distance sensors; currently unused beyond internal hub IMU.
- **USB**: Webcam connected to Control Hub USB-A via right-angle adapter; OTG cable routed under top plate.
- **Cable Management**: Velcro straps and cable ducts keep power leads secure; strain relief at hub connections.

### 4.3 Signal Integrity & EMI Mitigation
- Twisted motor leads for flywheels to reduce noise.
- Ferrite bead on USB cable near camera.
- Shielded servo extensions used for shooter servos due to proximity to flywheel motors.

## 5. Sensor Suite

| Sensor | Location | Purpose |
|--------|----------|---------|
| Integrated motor encoders | Drive motors | Velocity and position feedback for mecanum control |
| Integrated flywheel encoders | Launcher motors | Spin-up regulation and readiness detection |
| Control Hub IMU | Internal | Gyro/accel available for future upgrades (not used in TeleOp) |
| USB Camera (AprilTag) | Above launcher | Vision alignment and range estimation |
| Voltage/Current telemetry | Control Hub | Battery voltage monitoring in software |

## 6. Control Electronics Mounting
- Control Hub mounted on standoffs under top plate, oriented for easy USB and RJ45 access.
- Expansion Hub located adjacent to Control Hub with short XT30 power jumper.
- Power switch and XT30 battery lead accessible from driver-left side panel.
- REV bulkhead connectors for motor leads exit near each wheel to simplify service.

## 7. Bill of Materials (Major Components)

| Subsystem | Component | Qty | Notes |
|-----------|-----------|-----|-------|
| Drivetrain | goBILDA 96 mm mecanum wheels | 4 | Aluminum hubs, 6 mm D shaft |
| Drivetrain | REV HD Hex motors (20:1) | 4 | Integrated encoders |
| Intake | REV Core Hex CR servo | 1 | 5 V supply |
| Intake | 2" compliant wheels | 4 | Mounted on intake shaft |
| Transfer | REV Core Hex CR servo | 1 | Drives polycord belt |
| Launcher | REV Brushless motors | 2 | `DcMotorEx` ports via Expansion Hub |
| Launcher | Custom flywheel hubs | 2 | Machine shop part |
| Hood | REV Smart Servo | 1 | Angle control |
| Pusher | REV Smart Servo | 1 | Ball feed |
| Vision | Logitech C920 | 1 | USB camera |
| Lighting | REV Smart Servo + RGB bar | 1 | Status indicator |
| Control | REV Control Hub | 1 | Main controller |
| Control | REV Expansion Hub | 1 | Auxiliary controller |
| Power | REV 12V battery | 1 | Swappable |

## 8. Assembly Notes & Tolerances
- Maintain 0.25" clearance between intake roller and carpet when robot at rest.
- Ensure flywheel compression gap remains within 0.01" tolerance to prevent inconsistent launch.
- Use Loctite 243 on all high-speed shafts (drivetrain output hubs, flywheel shafts).
- Verify servo horns are centered during software zeroing; match software-defined neutral positions.
- Cable slack: leave 2" service loop for all hub connections to allow lid removal without unplugging.

## 9. Maintenance & Service Procedures
- **Pre-Match Checklist**:
  - Inspect flywheel bands for wear or debris.
  - Confirm intake/transfer belts tensioned and tracking.
  - Check mecanum rollers spin freely; remove trapped field elements.
  - Verify battery secure and voltage ≥ 12.5 V.
  - Confirm USB camera feed in FTC Dashboard (via software doc instructions).
- **Post-Match**:
  - Brush debris from intake and drivetrain.
  - Inspect wiring for loosened connectors; re-seat XT30s as necessary.
  - Review data logs for motor current spikes indicating mechanical binding.
- **Periodic Maintenance**:
  - Re-grease drivetrain bearings every 10 operating hours.
  - Replace polycord belt every 20 matches or when frayed.
  - Retune flywheel compression after any wheel or tire replacement.

## 10. Safety Considerations
- Flywheels enclosed in polycarbonate shielding; never operate with guard removed.
- Disable launcher motors before servicing intake or transfer mechanisms.
- Battery swap protocol: robot powered down, switch off, disconnect XT30 before removal.
- Keep fingers clear of mecanum rollers while powered; use wheel blocks during bench testing.
- Vision camera mount includes safety tie to prevent detachment during impacts.

## 11. Integration with Software
- Hardware names and port assignments must match those defined in `org.firstinspires.ftc.teamcode.subsystems`.
- Launcher compression and hood servo travel tuned to align with ballistic constants in software.
- Status LED servo positions correspond 1:1 with `StatusSubsystem.LightState`.
- Ensure cable routing does not obstruct camera field-of-view to maintain AprilTag detection reliability.

## 12. Future Enhancements
- Add field-centric drive using Control Hub IMU (requires software update).
- Integrate beam-break sensor in transfer for automatic feed lockout.
- Implement quick-release flywheel cartridge for rapid maintenance.
- Add adjustable intake pivot for mid-match clearing of obstacles.
- Upgrade status lighting to addressable LED strip driven by hub PWM.

## 13. Appendices

### A. Wiring Diagram (Summary)

```mermaid
graph LR
    battery[BATTERY 12V] --> switch[Main Switch]
    switch --> controlHub[REV Control Hub]
    switch --> expansionHub[REV Expansion Hub]
    controlHub -- RS485 --> expansionHub
    controlHub -- Motor Ports --> FL[Front Left Motor]
    controlHub -- Motor Ports --> FR[Front Right Motor]
    controlHub -- Motor Ports --> BL[Back Left Motor]
    controlHub -- Motor Ports --> BR[Back Right Motor]
    expansionHub -- Motor Ports --> LL[Left Launcher Motor]
    expansionHub -- Motor Ports --> RL[Right Launcher Motor]
    controlHub -- Servo Ports --> intakeServo[Intake CR Servo]
    controlHub -- Servo Ports --> conveyorServo[Conveyor CR Servo]
    controlHub -- Servo Ports --> statusServo[Status Servo]
    expansionHub -- Servo Ports --> hoodServo[Hood Servo]
    expansionHub -- Servo Ports --> pusherServo[Pusher Servo]
    controlHub -- USB --> webcam[USB Camera]
```

### B. Service Tools
- 2.5 mm & 3 mm hex drivers (ball-end recommended)
- 7 mm nut driver (mecanum wheel nuts)
- Calipers for flywheel gap measurement
- Belt tension gauge (or 500 g spring scale)
- Thread-locker (Loctite 243)
- Flush cutters and heat gun for wiring

---

For software interactions, refer to `docs/OverchargersRobotSoftwareDesignDocument.md`.

