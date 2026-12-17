# CLAUDE.md

## Project Overview

This is FRC Team 360's AdvantageKit swerve training repo. It is where the team develops simulation (maple-sim) and other improvements for RainMaker26 and RainMaker27 before moving them into season robot code. It is a Java project using WPILib for the FIRST Robotics Competition, built from the AdvantageKit TalonFX swerve template.

**The Gradle project lives in `AdvantageKit_TalonFXSwerveTemplate/`, not the repo root.** Run all Gradle commands from that folder. The root `vendordeps/` folder is not used by the build.

## Tech Stack

- Language: Java 17
- Build tool: Gradle (GradleRIO plugin 2026.2.1)
- Frameworks/Libraries: WPILib, AdvantageKit, CTRE Phoenix 6, PathPlanner, maple-sim, PhotonVision, Limelight, Studica (NavX)

## Vendor Dependencies & Javadocs

| Library        | Version    | Javadoc                                                                     | User Guide                                             |
| -------------- | ---------- | --------------------------------------------------------------------------- | ------------------------------------------------------ |
| WPILib         | 2026       | [Javadoc](https://github.wpilib.org/allwpilib/docs/release/java/index.html) | [Docs](https://docs.wpilib.org/en/stable/)             |
| CTRE Phoenix 6 | 26.3.0     | [Javadoc](https://api.ctr-electronics.com/phoenix6/stable/java/index.html)  | [Docs](https://v6.docs.ctr-electronics.com/en/stable/) |
| PathplannerLib | 2026.1.2   | [Javadoc](https://pathplanner.dev/api/java/)                                | [Docs](https://pathplanner.dev/home.html)              |
| AdvantageKit   | 26.0.2     | [Javadoc](https://docs.advantagekit.org/javadoc/)                           | [Docs](https://docs.advantagekit.org/)                 |
| maple-sim      | 0.4.0-beta | [Javadoc](https://shenzhen-robotics-alliance.github.io/maple-sim/javadocs/) | [Docs](https://shenzhen-robotics-alliance.github.io/maple-sim/) |
| PhotonLib      | v2026.3.4  | [Javadoc](https://javadocs.photonvision.org/release/)                       | [Docs](https://docs.photonvision.org/en/latest/)       |
| Studica (NavX) | 2026.0.0   | —                                                                           | —                                                      |

## WPILib Command Composition Quick Reference

When reviewing or writing command compositions, use these exact semantics. Do not guess:

| Method          | Group Type               | Ends When                                                          |
| --------------- | ------------------------ | ------------------------------------------------------------------ |
| `alongWith()`   | `ParallelCommandGroup`   | **ALL** commands finish                                            |
| `raceWith()`    | `ParallelRaceGroup`      | **ANY** command finishes                                           |
| `deadlineFor()` | `ParallelDeadlineGroup`  | The **deadline** (calling) command finishes, interrupts all others |
| `andThen()`     | `SequentialCommandGroup` | Commands run in order, ends when last finishes                     |

### Command lifecycle types

| Factory / Class                | Behavior                                                                                        |
| ------------------------------ | ----------------------------------------------------------------------------------------------- |
| `InstantCommand` / `runOnce()` | Runs once, finishes immediately                                                                 |
| `RunCommand` / `run()`         | Runs every cycle, **never finishes on its own**                                                 |
| `runEnd()`                     | Runs every cycle with an end action, **never finishes on its own**                              |
| `startEnd()`                   | Runs a start action on init; runs an end action when interrupted, **never finishes on its own** |

### Common pitfalls

- **PathPlanner NamedCommands must terminate.** An infinite command (e.g., `run()`) will stall the entire auto sequence.
- **CTRE `StatusSignal` values must be refreshed** before reading; stale signals return old data silently.
- **High-frequency odometry** runs on `PhoenixOdometryThread`. Take `Drive.odometryLock` when touching shared odometry state, and do not also refresh odometry-thread signals from `periodic()`.
- **maple-sim owns the simulated chassis in SIM.** Module and gyro IO read from the `SwerveDriveSimulation`. Pose resets must go through the reset callback passed to `Drive` (`driveSimulation::setSimulationWorldPose`), or the simulated robot and odometry will disagree.
- **Tuner X files in `generated/` are generated.** Prefer regenerating over hand-editing. If hand-edits are needed, keep them small and comment them so they survive a regeneration.

## Project Structure

```
.github/workflows/                 # CI and Claude workflows (run inside the project folder)
AdvantageKit_TalonFXSwerveTemplate/
├── build.gradle, gradlew          # Gradle project root: run commands here
├── vendordeps/                    # Vendor dependencies used by the build
└── src/main/java/frc/robot/
    ├── Main.java                  # Entry point (do not modify)
    ├── Robot.java                 # LoggedRobot: AdvantageKit logger setup and mode lifecycle
    ├── RobotContainer.java        # Picks DriveConfig by RobotType, builds IO by Mode, bindings
    ├── Constants.java             # Mode (REAL/SIM/REPLAY), RobotType, roboRIO serial detection
    ├── generated/                 # Tuner X files (TunerConstants = template example, Drivebase2025)
    ├── commands/                  # DriveCommands: joystick drive, characterization
    ├── subsystems/
    │   ├── drive/                 # Drive, DriveConfig, Module, Gyro/Module IO (TalonFX, Sim, MapleSim)
    │   ├── vision/                # Vision, VisionIO (Limelight, PhotonVision, PhotonVision sim)
    │   ├── Launcher/              # Flywheel and its IO layers
    │   └── Roller.java
    └── util/                      # PhoenixUtil, LocalADStarAK
```

## Mode vs. Robot Type

`Constants.java` defines two independent settings:

- **`Mode`** (REAL, SIM, REPLAY) decides which IO implementations are created. On a roboRIO it is always REAL. Off the robot, change `Constants.simMode`.
- **`RobotType`** (COMPBOT_2024, COMPBOT_2025, COMPBOT_2026) decides which configuration is built, e.g. which `DriveConfig`. On a roboRIO it is detected from the roboRIO serial number. Off the robot, change `Constants.simRobot`. For REPLAY it must match the robot that recorded the log.

`RobotContainer` is the only place that reads `RobotType`. Everything else receives its configuration through its constructor. Do not read drivetrain constants statically inside the drive package.

To add a drivebase: generate its file with Tuner X into `generated/`, rename the class, add a factory method to `DriveConfig`, and add a case to the robot type switch in `RobotContainer`.

## Setup Commands

Prerequisites: install WPILib (https://docs.wpilib.org/en/stable/docs/getting-started/getting-started-frc-control-system/wpilib-setup.html)

From `AdvantageKit_TalonFXSwerveTemplate/`:

```
./gradlew build          # Build the project
./gradlew deploy         # Deploy to the robot (when connected to the robot network)
./gradlew simulateJava   # Simulate robot code locally (maple-sim)
```

## Testing

JUnit 5 is configured, but there is no `src/test` directory yet. When tests are added, run them with `./gradlew test`, and run them before committing.

## Formatting

Formatting uses Spotless with Google Java Format.

- Check formatting: `./gradlew spotlessCheck`
- Apply formatting: `./gradlew spotlessApply`

## Code Patterns

- Use command-based programming. Subsystems own hardware; commands define actions.
- Subsystems extend `SubsystemBase`.
- Subsystems have IO layers with hardware-specific implementations, following FRC 6328's AdvantageKit architecture (`ModuleIO` → `ModuleIOTalonFX`, `ModuleIOSim`, `ModuleIOMapleSim`).
- Every mode in `RobotContainer` (REAL, SIM, REPLAY) must construct every subsystem. In REPLAY, use the empty IO implementation (e.g., `new GyroIO() {}`), never a hardware IO.
- Use AdvantageKit's `@AutoLog` on IO input classes for hardware telemetry.
- Use `Logger.recordOutput()` for all other values, grouped by subsystem, class, or state.
- Do not read hardware directly outside an IO implementation. Everything that drives decisions must flow through logged inputs, or log replay breaks.
- **Infrastructure constants** (CAN IDs, sensor ports, physical hardware config) go in `Constants.java`, the Tuner X files in `generated/`, or a subsystem constants class such as `VisionConstants`.
- **Tuning constants** (PID gains, setpoints, tolerances, speeds) should be named `private static final` variables in the file where they are used.
- Avoid unnamed literals. Give values descriptive names **with units** (e.g., `MAX_VELOCITY_MPS`, `STALL_CURRENT_AMPS`, `TIMEOUT_SECONDS`).

## Naming Conventions

### States (Enum Values)

Use `ALL_CAPS` with underscores for separation:

- **Present participles** for action states: `INTAKING`, `SHOOTING`, `SPINNING_UP`, `AIMING`
- **Adjectives/nouns** for condition states: `IDLE`, `READY_TO_FIRE`, `AT_SETPOINT`, `DISABLED`
- Always spell out words fully (no "2" for "TO", "4" for "FOR")

### Commands

**Command classes:** PascalCase with a `Command` suffix, e.g. `DriveToPositionCommand`, `AutoAlignCommand`

**Command factory classes:** plural noun + `Commands` holding static factories, e.g. `DriveCommands`

**Robot action methods:** camelCase, verb-first, e.g. `joystickDrive()`, `driveToPosition()`, `alignToTarget()`

- Avoid the "Cmd" abbreviation. Use the full "Command" suffix or drop it.

### Classes

- **Subsystems:** PascalCase nouns with no "Subsystem" suffix, e.g. `Drive`, `Vision`, `Flywheel`
- **IO interfaces:** `<Subsystem>IO`, e.g. `ModuleIO`, `GyroIO`, `FlywheelIO`
- **IO implementations:** `<Subsystem>IO<Type>`, e.g. `ModuleIOTalonFX`, `ModuleIOMapleSim`, `GyroIOPigeon2`, `VisionIOLimelight`
- **Utility classes:** descriptive purpose + type suffix, e.g. `PhoenixUtil`, `AllianceFlipUtil`
- **Packages:** lowercase (`drive`, `vision`). Prefer lowercase for new packages.

## PR Review Guidelines

When reviewing a PR, follow these rules strictly:

- **Focus on breaking changes, not nitpicks.** Flag things that could break the robot, change runtime behavior unexpectedly, or affect another mode (REAL, SIM, REPLAY) or robot type (COMPBOT_2024, COMPBOT_2025, COMPBOT_2026). Do not nitpick style, naming, or minor conventions. Trust the author.
- **Only review lines that are part of the PR diff.** Do not flag pre-existing issues in files the PR touches. Much of this repo is upstream AdvantageKit template code. If a line was not added or modified in the diff, do not comment on it.
- **Focus on correctness and intent of the PR.** Check that the changed code does what the PR description says and does not introduce new issues. Do not expand scope beyond the PR's purpose.
- **CI status:** Only Build and Format Check are merge blockers. Simulation Test runs only when started by hand until automated sim test support is added.

### What counts as a breaking change

Flag these. They can break the robot, a mode, or a robot type:

- **Behavioral changes:** command lifecycle changes (e.g., `runEnd` to `runOnce`), removed stop/cleanup actions, changed motor inversions, encoder offsets, or gyro direction
- **Cross-config impact:** changes to shared code (`Drive`, `DriveConfig`, `RobotContainer`, command factories) that affect a robot type or mode other than the one being worked on
- **Swerve config changes:** edits to module CAN IDs, encoder offsets, gear ratios, wheel radius, or current limits in `generated/` with no stated reason
- **Mode coverage:** a subsystem not constructed in one of REAL, SIM, or REPLAY, or a hardware IO used in REPLAY
- **Replay safety:** hardware reads, `Timer.getFPGATimestamp()`, or other nondeterministic inputs used for decisions outside an IO layer
- **Sim/odometry consistency:** pose resets that bypass the maple-sim reset callback, or shared odometry state accessed without `Drive.odometryLock`
- **Robot detection:** changes to roboRIO serial numbers or the `RobotType` switch that could make a robot load the wrong config
- **CAN ID conflicts:** two devices sharing the same ID on the same bus
- **Disabled functionality:** commented-out periodic calls, safety checks, or sensor reads that other code depends on
- **API signature changes:** renamed or removed public methods that may have callers outside the diff

### What is NOT worth flagging

Do not comment on these unless they cause a breaking change:

- Style, formatting, or naming preferences (Spotless handles formatting)
- Missing Javadoc or comments
- Unnamed numeric literals in test or tuning bindings
- Code organization or method extraction choices
- Conventions from the checklist below that do not affect correctness

## Code Review Checklist

Use this checklist as a reference for what good code looks like, but **only flag items from it if they are a breaking change or correctness issue**, not as standalone nitpicks. Apply it **only to lines added or modified in the PR diff**.

### Static Analysis & Safety

- [ ] All loops have clear termination conditions (no unbounded while loops)
- [ ] No recursion (stack overflow risk in real-time systems)
- [ ] All return values are checked or explicitly ignored with a comment (e.g., Phoenix `StatusCode`; use `PhoenixUtil.tryUntilOk` for configs)
- [ ] No dynamic allocation in periodic/command execution (only in initialization)
- [ ] Constants are final and immutable where possible

### Code Clarity

- [ ] Variable scope minimized (declare variables close to usage)
- [ ] Infrastructure constants in `Constants.java` / `generated/` / subsystem constants classes; tuning values as named constants in their usage file
- [ ] No unnamed numeric literals: all values have descriptive names with units
- [ ] Method names clearly describe what they do (verb-noun pattern)
- [ ] Complex boolean expressions extracted to named variables
- [ ] Public API has Javadoc with @param and @return tags. Suggest the [Javadoc guide](https://www.baeldung.com/javadoc) when relevant.

### Robotics-Specific

- [ ] Commands have clear `isFinished()` conditions or are bound/sequenced so that they stop when instructed (no infinite commands without interruption)
- [ ] Sensor values validated/clamped before use
- [ ] Units documented in variable names or comments (meters, radians, etc.), or use WPILib `Units`/measure types
- [ ] Resource ownership clear (one subsystem per hardware device)
- [ ] All subsystems constructed in every mode (REAL, SIM, REPLAY)
- [ ] No NI Driver Station artifacts in source files. The DS enable shortcut inserts `\[]` into the focused window, and pressing Enter to disable can insert stray newlines. Flag any `\[]` occurrences or unexpected blank lines that may have been typed while the DS was focused.

## Do

- Write clear, commented code
- Add Javadoc comments to public methods
- Keep files small and focused
- Log important values with AdvantageKit for debugging
- Use units consistently (meters, radians, seconds)
- Pass configuration in through constructors rather than reading it statically

## Don't

- Hard-code CAN IDs or port numbers outside the constants files
- Use unnamed numeric literals. Always use named constants with descriptive names.
- Leave any subsystem unconstructed in a `RobotContainer` mode
- Delete existing tests
- Modify vendor dependencies without team discussion
- Delete the coconut (`coconut.jpg`)

## Ask First

- Before adding new dependencies
- Before restructuring folders (including moving the Gradle project out of `AdvantageKit_TalonFXSwerveTemplate/`)
- Before changing CAN IDs, encoder offsets, roboRIO serial numbers, or motor configurations
- Before regenerating or hand-editing files in `generated/`
- Before modifying autonomous routines or PathPlanner settings
