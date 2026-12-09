# BioBuzz — Waldon Robotics 12862 Project Documentation

> [!NOTE]
> **Robot:** BioBuzz · **Team:** Waldon Robotics #12862 · **Season:** FTC 2026-2027
> **Repo:** [WaldonRobotics12862/Pedro-Pathing-Quickstart](https://github.com/WaldonRobotics12862/Pedro-Pathing-Quickstart) · **Branch:** `rahul`

---

## Robot Overview

BioBuzz is a ball-launching FTC robot built on a **mecanum drivetrain** with a **SparkFun OTOS** sensor for odometry, **AprilTag vision** for alliance-aware target ranging, and **NeoPixel LED** status feedback. The game mechanism pipeline is:

```mermaid
flowchart LR
    A["Intake Motor + Stinger"] -->|pulls balls in| B["Ball Storage"]
    B -->|Car Wash fans push balls| C["Feeder / Car Wash"]
    C -->|through Launch Gate| D["Launcher Flywheel"]
    V["HiveVision (AprilTags + Mag Sensor)"] -->|distance -> RPM| D
    D -->|speed = height / distance| E["Ball Launched"]
```

| System | What it does |
|---|---|
| **Drivetrain** | 4-wheel mecanum, field-centric drive via Pedro Pathing (`Foresight`) |
| **Intake & Stinger** | Single motor pulls balls into on-board storage; `Stinger` servo deploys/retracts |
| **Feeder (Car Wash)** | Two top-mounted vertical CR servos push stored balls toward the launcher |
| **Launch Gate** | Servo gate controls ball flow into the launcher |
| **Launcher** | Flywheel motor with tuned velocity PIDF; RPM controls launch height/distance |
| **Vision & Alliance** | `HiveVision` uses `Webcam 1` (AprilTag clusters/tags) and magnetic sensor (`mag`) for alliance & target distance |
| **LED Feedback** | Custom `NeoDriver` I2C NeoPixel controller shows init, alliance color, and target lock |
| **Localizer** | SparkFun OTOS (`OTOSLocalizer` in `Constants.create`; `WaldonOTOSLocalizer` in tuning) |

---

## Hardware Map — `biobuzz.xml`

Active configuration file: `TeamCode/src/main/res/xml/biobuzz.xml`

### USB / Camera

| Device Type | Device Name | Serial / Details | Purpose |
|---|---|---|---|
| Webcam | `Webcam 1` | `94C4BF60` (640×480) | AprilTag vision (`HiveVision`) & dashboard stream |

### Expansion Hub 2 (port 2)

| Port / Bus | Type | Device Name | Purpose |
|---|---|---|---|
| Motor 0 | goBILDA 5202 | `Front Left` | Drivetrain |
| Motor 1 | goBILDA 5202 | `Back Left` | Drivetrain |
| Motor 3 | goBILDA 5202 | `IntakeMotor` | Intake system |
| Servo 2 | CR Servo | `Car Wash Left` | Feeder fan (left) |
| Digital 0 | DigitalDevice | `right_eye` | Digital LED eye (configured in XML) |
| Digital 2 | DigitalDevice | `left_eye` | Digital LED eye (configured in XML) |
| Digital 7 | DigitalDevice | `mag` | Magnetic alliance sensor (active-low: magnet placed = `BLUE`, no magnet = `RED`) |
| I2C Bus 0, Port 0 | `NeoDriver` | `led` | Adafruit NeoDriver I2C NeoPixel strip (`0x60`) |

### Control Hub (port 173)

| Port / Bus | Type | Device Name | Purpose |
|---|---|---|---|
| Motor 0 | goBILDA 5202 | `Front Right` | Drivetrain |
| Motor 1 | goBILDA 5202 | `Back Right` | Drivetrain |
| Motor 3 | goBILDA 5202 | `LauncherMotor` | Ball launcher flywheel |
| Servo 0 | CR Servo | `Car Wash Right` | Feeder fan (right) |
| Servo 2 | Servo | `Stinger` | Intake stinger servo |
| Servo 4 | Servo | `Launch Gate` | Ball gate |
| I2C Bus 1, Port 1 | SparkFun OTOS | `otos` | Odometry / localization |

> [!IMPORTANT]
> Only `TeamCode/src/main/res/xml/biobuzz.xml` reflects the current robot hardware mapping. Ignore all other `.xml` files in `TeamCode/src/main/res/xml/`.

---

## Project Structure

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── ExampleTeleOp.java              ← Main driver-controlled OpMode ("Example TeleOp")
├── LH_Simple_28.java               ← Active competition auton (Left-hand, 28s wait/routine)
├── LH_Simple_48.java               ← Active competition auton (Left-hand, 48-tile drive & wait)
├── RH_Simple_28.java               ← Active competition auton (Right-hand, 28s routine)
├── AutonTest.java                  ← @Disabled sandbox autonomous ("Mr. Cox")
├── AutonTestDiego.java             ← @Disabled Diego's autonomous sandbox
├── AutonTestIshaan.java            ← @Disabled Ishaan's autonomous sandbox
├── AutonTestNischay.java           ← @Disabled Nischay's autonomous sandbox
├── AutonTestSahas.java             ← @Disabled Sahas's autonomous sandbox
├── AutonTest_Sahas.java            ← @Disabled Sahas's autonomous sandbox (alt)
├── AutoPath2.java                  ← @Disabled autonomous path test
├── AutoPath3.java                  ← @Disabled autonomous path test
├── subsystems/
│   ├── IntakeSubsystem.java        ← Intake motor + Stinger servo + Ivy commands
│   ├── FeederSubsystem.java        ← Car Wash + Launch Gate + Ivy commands
│   ├── LauncherSubsystem.java      ← Launcher flywheel RPM, PIDF, distance calc + Ivy commands
│   ├── HiveVision.java             ← AprilTag VisionPortal, alliance mag sensor, LED target lock
│   └── NeoDriver.java              ← Custom I2C Adafruit NeoDriver (SeeSaw) hardware device
└── pedro/
    ├── Constants.java              ← Drivetrain, OTOS, Foresight config
    ├── WaldonOTOSLocalizer.java    ← Custom OTOS localizer (heading offset & 1.15x scaling)
    ├── Tuning.java                 ← Pedro auto-tuning entry point
    └── procedures/                 ← 9 tuning procedure classes
        ├── ForesightTuner.java
        ├── MecanumTuner.java
        ├── OTOSTuner.java
        ├── OctoQuadTuner.java
        ├── PinpointTuner.java
        ├── Tests.java
        ├── ThreeWheelIMUTuner.java
        ├── ThreeWheelTuner.java
        └── TwoWheelTuner.java
```

---

## Subsystem Architecture

Each mechanism subsystem follows a consistent pattern with low-level hardware methods and composable Ivy `Command` factories:

```mermaid
classDiagram
    class IntakeSubsystem {
        -DcMotor intakeMotor
        -Servo stinger
        -double intakePower
        -double stingerDeploy = 0.5
        -double stingerRetract = 1.0
        +setPower(double)
        +deplyStinger()
        +retractStinger()
        +stop()
        +getPower() double
        +runForward() Command
        +runReverse() Command
        +stopCommand() Command
        +stingerOut() Command
        +stingerRetract() Command
        +teleopToggle(BooleanSupplier, BooleanSupplier, BooleanSupplier) Command
    }
    class FeederSubsystem {
        -CRServo carWashLeft
        -CRServo carWashRight
        -Servo launchGate
        +engage()
        +disengage()
        +reverse()
        +runCarWash()
        +runCarWashBackwards()
        +stopCarWash()
        +openGate()
        +closeGate()
        +feedCommand() Command
        +stopCommand() Command
        +teleopHoldToFeed(BooleanSupplier, BooleanSupplier) Command
    }
    class LauncherSubsystem {
        -DcMotorEx launcherMotor
        -double targetRpm
        +setTargetRpm(double)
        +incrementRpm()
        +decrementRpm()
        +resetRpm()
        +stop()
        +getTargetRpm() double
        +getActualRpm() double
        +getActualTicksPerSec() double
        +getPIDFCoefficients() PIDFCoefficients
        +calculateRpmForDistance(double)$ double
        +runAtRpm(double) Command
        +stopCommand() Command
        +teleopDpadControl(...) Command
    }
    class HiveVision {
        -AprilTagProcessor aprilTag
        -VisionPortal visionPortal
        -DigitalChannel allianceSensor
        -NeoDriver LED
        +getAlliance() Alliance
        +isMagnetDetected() boolean
        +getDistanceToTarget(Alliance) double
        +seesAnyCluster(Set~String~) boolean
        +waitForHiveGroupA() Command
        +waitForHiveGroupB() Command
        +getLastDetectedClusterName() String
        +getLastPercentFound() int
        +close()
    }
```

### Layer 1 — Low-Level Methods

| Subsystem | Key Methods |
|---|---|
| **IntakeSubsystem** | `setPower(double)`, `stop()`, `getPower()`, `deplyStinger()`, `retractStinger()` |
| **FeederSubsystem** | `engage()`, `disengage()`, `reverse()`, `openGate()`, `closeGate()`, `runCarWash()`, `runCarWashBackwards()`, `stopCarWash()` |
| **LauncherSubsystem** | `setTargetRpm(double)`, `incrementRpm()`, `decrementRpm()`, `resetRpm()`, `stop()`, `getTargetRpm()`, `getActualRpm()`, `getActualTicksPerSec()`, `getPIDFCoefficients()`, `calculateRpmForDistance(double)` |
| **HiveVision** | `getAlliance()`, `isMagnetDetected()`, `getDistanceToTarget(Alliance)`, `seesAnyCluster(Set<String>)`, `getLastDetectedClusterName()`, `getLastPercentFound()`, `close()` |
| **NeoDriver** | `initializeNeoPixels()`, `setPixelColor(...)`, `setPixelRangeColor(...)`, `show()` |

### Layer 2 — Ivy Command Factories

| Subsystem | Reusable Commands | TeleOp Commands |
|---|---|---|
| **Intake** | `runForward()`, `runReverse()`, `stopCommand()`, `stingerOut()`, `stingerRetract()` | `teleopToggle(aBtn, bBtn, triggerBtn)` |
| **Feeder** | `feedCommand()`, `stopCommand()` | `teleopHoldToFeed(feedBtn, reverseBtn)` |
| **Launcher** | `runAtRpm(rpm)`, `stopCommand()` | `teleopDpadControl(autoUp, down, left, right, [distSupplier,] x, y)` |
| **HiveVision** | `waitForHiveGroupA()`, `waitForHiveGroupB()` | — |

---

## TeleOp Controls & LED Status

`ExampleTeleOp.java` — registered as `"Example TeleOp"`

### Gamepad 1 — Driver (Drivetrain)

| Control | Action |
|---|---|
| **Left Stick** | Translate (field-centric) |
| **Right Stick X** | Rotate |
| **A Button** | Reset robot heading to `0°` while keeping current `(x, y)` pose |

### Gamepad 2 — Operator (Mechanisms)

| Control | Action |
|---|---|
| **A** (toggle) | Intake forward ON / OFF (`+1.0` / `0.0`) |
| **B** (toggle) | Intake reverse ON / OFF (`-1.0` / `0.0`) |
| **D-Pad Up** (hold) | Launcher: auto distance-based RPM via `HiveVision` (`2075`–`3500` RPM) |
| **D-Pad Down** (press) | Launcher: start at `2075` RPM or `+50` RPM |
| **D-Pad Left** (press) | Launcher: reset to `2075` RPM (`START_RPM`) |
| **D-Pad Right** (press) | Launcher: stop (`0` RPM) |
| **X** (hold) | Launcher: decrease RPM by `50` (`RPM_STEP`) |
| **Y** (hold) | Launcher: increase RPM by `50` (`RPM_STEP`) |
| **Left Bumper** (hold) | Feed (open gate + run car wash) **and** deploy `Stinger` (`0.5`; retracts to `1.0` when released) |
| **Right Bumper** (hold) | Reverse feeder (close gate + `runCarWashBackwards()`) |

### NeoPixel LED Status (`led` — 8 pixels)

| Lifecycle / State | Pixels | Color / Behavior |
|---|---|---|
| `init()` | `0..7` | `LIME` |
| `start()` | `1..6` | `BLACK` (cleared at OpMode start) |
| `loop()` — Alliance | `0` and `7` | `BLUE` when magnet is placed (`mag.getState() == false`), `RED` when no magnet is detected (`mag.getState() == true`) |
| `loop()` — Target Lock | `1..6` | `RED` when alliance AprilTag/cluster seen (`\|roll\| < 90°`, 300 ms debounce), else `BLACK` |
| `stop()` | `0..7` | `BLACK` |

---

## Vision & Alliance Detection (`HiveVision.java`)

- **Camera:** `Webcam 1` at `640×480` (Logitech C270 pre-calibrated resolution), streamed to FTC Dashboard at 1 FPS.
- **Alliance Sensor:** `DigitalChannel` `"mag"` (`INPUT` mode, active-low). Magnet placed = **Blue** (`getState() == false` → `Alliance.BLUE`); no magnet detected = **Red** (`getState() == true` → `Alliance.RED`).
- **Target Tags & Clusters (`\|roll\| < 90°`):**
  - **Red Alliance:** Tags `30–33` (Red Scoring) and `34–37` (Red Audience)
  - **Blue Alliance:** Tags `38–41` (Blue Audience) and `42–45` (Blue Scoring)
  - **Hive Groups (Auton helpers):** Group A (`34–37`, `42–45`) via `waitForHiveGroupA()`; Group B (`30–33`, `38–41`) via `waitForHiveGroupB()`.

---

## Pedro Pathing Configuration

Configured in `pedro/Constants.java`:

### Mecanum Drivetrain
- **Motor directions:** Front Left & Back Left = `FORWARD`, Front Right & Back Right = `REVERSE`

### OTOS Localizer
- **Sensor:** SparkFun OTOS (`"otos"`) on Control Hub I2C bus 1, port 1
- **Linear scalar:** `1.03`
- **Angular scalar:** `0.9976`
- **Offset:** `(0.31496, 1.363)` inches
- **Localizer:** `Constants.create(hardwareMap)` uses Pedro's `OTOSLocalizer`; `Tuning.java` uses `WaldonOTOSLocalizer` (adds `π/2` heading offset and `1.15×` linear pose/velocity scaling).

### Foresight Path Following (tuned values)
| Parameter | Value |
|---|---|
| Max forward velocity | 88.74 in/s |
| Max strafe velocity | 72.78 in/s |
| Natural forward deceleration | 36.79 in/s² |
| Natural strafe deceleration | 78.86 in/s² |
| Heading feedback | 0.432 (proportional) |

---

## Launcher Constants & PIDF

Configured in `subsystems/LauncherSubsystem.java`:

| Constant / Setting | Value | Notes |
|---|---|---|
| `TICKS_PER_REV` | `28.0` | Bare motor encoder ticks/rev (`* 3.7` commented out) |
| Motor Direction | `REVERSE` | Zero-power behavior: `BRAKE`, mode: `RUN_USING_ENCODER` |
| Velocity PIDF | `P=140.0, I=0.250, D=0.0, F=13.50` | Tuned velocity PIDF (previously `P=10, I=3, D=0, F=0`) |
| `START_RPM` | `2075.0` | Default starting & fallback RPM |
| `RPM_STEP` | `50.0` | Increment/decrement step |
| `MAX_RPM` | `6000.0` | Hard safety cap |
| `MIN_AUTO_RPM` | `2075.0` | Minimum auto-distance RPM (at `<= 57.5` in) |
| `BASE_DISTANCE_INCHES` | `57.5` | Reference AprilTag distance in inches |
| `RPM_PER_INCH` | `18.0` | Slope added per inch beyond `57.5` in |
| `MAX_AUTO_RPM` | `3500.0` | Maximum auto-distance RPM |

> [!IMPORTANT]
> Launcher speed directly controls ball launch height/range. `calculateRpmForDistance(d)` returns `START_RPM` (`2075`) if no tag is seen (`d <= 0`), `MIN_AUTO_RPM` (`2075`) for `d <= 57.5"`, and `min(2075 + (d - 57.5) * 18.0, 3500)` beyond `57.5"`.

---

## Feeder & Intake Constants

### Feeder (`subsystems/FeederSubsystem.java`)
| Constant / Behavior | Value | Notes |
|---|---|---|
| `GATE_OPEN` | `0.5` | Servo position when feeding |
| `GATE_CLOSED` | `0.95` | Servo position when idle or reversing |
| `runCarWash()` | Left `1.0`, Right `-1.0` | Reversed for top-mounted car wash servos |
| `runCarWashBackwards()` | Left `1.0`, Right `-1.0` | Currently matches `runCarWash()` power signs |

### Intake (`subsystems/IntakeSubsystem.java`)
| Field | Value | Notes |
|---|---|---|
| `stingerDeploy` | `0.5` | Servo position when deployed (`left_bumper` held) |
| `stingerRetract` | `1.0` | Servo position when retracted (`stingerRetract()` command uses `0`) |

---

## Autonomous OpModes

### Active Competition OpModes (all set `preselectTeleOp = "ExampleTeleOp"`)

| OpMode | Registered Name | Start Pose | Routine Summary |
|---|---|---|---|
| `LH_Simple_28` | `"LH_Simple_28"` | `(62, 132, -90°)` | Spin launcher at `1400` RPM → line to `(61, 119)` → wait 10s → feed + intake 5s → stop intake/feeder → curve to `(20, 121, 173.41°)` |
| `LH_Simple_48` | `"LH_Simple_48"` | `(61, 130, -90°)` | Spin launcher at `1400` RPM → line to `(61, 70.33)` → wait 18s → reverse-tangent to `(61, 119)` → feed + intake 5s → stop all → curve to `(18.00, 120.83, 180°)` |
| `RH_Simple_28` | `"RH_Simple_28"` | `(56.6, 9, 90°)` | Spin launcher at `1400` RPM → line to `(56.6, 20)` → wait 1s → feed + intake 4s → stop intake/feeder → curve to `(14, 92, 90°)` → stop launcher |

### Disabled Sandbox / Test OpModes (`@Disabled`)

`AutonTest` (`"Mr. Cox"`), `AutonTestDiego` (`"AutoPath"`), `AutonTestIshaan` (`"AutonTestIshaan"`), `AutonTestNischay`, `AutonTestSahas` (`"AutonTestSahas"`), `AutonTest_Sahas` (`"AutoPath"`), `AutoPath2` (`"AutoPath2"`), `AutoPath3` (`"AutoPath3"`).

---

## Dependencies

Configured in `build.dependencies.gradle` and `TeamCode/build.gradle`:

| Library | Version | Purpose |
|---|---|---|
| `org.firstinspires.ftc:*` (`Vision`, `RobotCore`, etc.) | 12.0.0 | FTC SDK & AprilTag/VisionPortal support |
| `com.pedropathing:revhub` | 3.0.2 | Pedro Pathing core & REV Hub hardware integration |
| `com.pedropathing.ivy:pedro` | 1.1.1 | Ivy command framework & Pedro integration |
| `com.pedropathing:tuning` | 1.0.3 | Auto-tuning procedures |
| `com.acmerobotics.dashboard:dashboard` | 0.4.16 | FTC Dashboard live telemetry & camera streaming |
| `page.j5155.AdvantageScope:lite` | v26.0.0 | AdvantageScope lite logging library |

---

## Ivy Command Framework — Quick Reference

The project uses **Pedro Pathing Ivy** for command-based robot control.

| Pattern | Usage |
|---|---|
| `Commands.infinite(runnable)` | Runs forever until interrupted (teleop loops) |
| `Commands.instant(runnable)` | Runs once immediately |
| `Commands.waitMs(ms)` | Waits a duration |
| `Commands.waitUntil(condition)` | Waits until condition is true |
| `new CommandBuilder()` | Custom command with `.setStart()`, `.setExecute()`, `.setDone()`, `.setEnd()` |
| `.requiring(objects...)` | Declares resource requirements for conflict resolution |
| `Groups.sequential(cmds...)` | Runs commands in sequence |
| `Groups.parallel(cmds...)` | Runs commands simultaneously |
| `Groups.race(cmds...)` | Runs until first finishes |
| `Scheduler.schedule(cmds...)` | Schedules commands for execution |
| `Scheduler.execute()` | Ticks all scheduled commands (call in `loop()`) |

---

*Last updated: 2026-12-08*
