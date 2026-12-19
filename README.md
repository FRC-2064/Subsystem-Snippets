# FRC 2064 Subsystem Snippets

If you look at the two intakes in here, one rotates down to the floor and the other one slides straight out. Either way we still have to run the rollers, figure out if they're jammed and decide what to do when we let go of the trigger.

That's the idea behind this repo. You can take the parts that make sense for this year's robot and see how they work together in a running WPILib project. There are two intakes, two elevators and a handful of other mechanisms on the same controller, so the bindings here are for trying things out in sim.

## Try the elevator

Use a Java 25 JDK and the Gradle wrapper in this repo. The build runs Spotless and can reformat files in your checkout.

```sh
./gradlew build
./gradlew run -PsimGui
```

Select **Default Teleop**, set up a controller on port 0 and enable teleop in the simulation. Press **Y**. Both elevators get a request to go to L4. Press **D-pad down** to stow them.

If you're trying to figure out why an elevator didn't move, follow that button press through the code.

1. [DefaultTeleopOpMode](src/main/java/frc/robot/opmodes/DefaultTeleopOpMode.java) calls `goTo` on both elevators in parallel.
2. [Elevator](src/main/java/frc/robot/subsystems/elevator/Elevator.java) defines what L4 means for the straight elevator. In this example it's 60 inches. The [pivoting elevator](src/main/java/frc/robot/subsystems/pivotelevator) has to deal with the angle of the pivot and the wrist as well.
3. The elevator has to home before it can move to the requested height. In AdvantageScope, compare `Elevator/Goal` and `Elevator/TargetHeight` with `Elevator/Homed` and `Elevator/State`. You can have the right goal selected and still be waiting for the elevator to home.

For a headless run with the Driver Station bridge, use `./gradlew run`. **Vision Demo** has the tag aiming and lineup controls. The autonomous examples are **Default Auto**, **Choreo: Intake & Shoot** and **Choreo + Vision Lineup**. The [SysId utility OpModes](src/main/java/frc/robot/opmodes/sysid/SysIdOpMode.java) cover 20 axes.

## Using part of this on the robot

Start with the package you want under [subsystems](src/main/java/frc/robot/subsystems). For the elevator, copy the whole [elevator folder](src/main/java/frc/robot/subsystems/elevator) so you get the IO code along with the goals and constants. Follow the imports into [lib](src/main/java/frc/robot/lib) for the helpers it uses.

- Check the [vendor dependencies](vendordeps) against the versions in your project. [Constants](src/main/java/frc/robot/Constants.java) has the buses, loop period, field and mode selection.
- Look at [Robot.java](src/main/java/frc/robot/Robot.java) for how we create each mechanism. The mode determines which IO we pass to the elevator. We use TalonFX control on the robot, a physics model in sim and an empty IO implementation when replaying logged inputs.
- Go through [ElevatorConstants](src/main/java/frc/robot/subsystems/elevator/ElevatorConstants.java) and the goals in `Elevator` together. Measure the travel per rotation, limits and carriage mass. Check the IDs, inversion, gains, current limits and homing direction for your hardware. A height that worked on one elevator can be well past the top of another.

## Where to find things

The paths in this section are relative to [frc/robot](src/main/java/frc/robot).

| Package | Example |
| --- | --- |
| `subsystems/drive` | Phoenix 6 swerve, field-centric drive, X-lock and vision timestamps |
| `subsystems/vision` | Limelight 4 and PhotonVision inputs, simulated cameras, rejecting bad poses and aiming at a tag |
| `auto` | Choreo path following, alliance flipping, event markers, wheel forces and handing off to vision for the final lineup |
| `subsystems/elevator`, `subsystems/pivotelevator` | Homing a dual-Kraken elevator and sequencing a retract, swing and extension with a wrist |
| `subsystems/arm`, `subsystems/doublearm` | Single joint with a fused CANcoder, or shoulder and elbow with inverse kinematics and coupled gravity compensation |
| `subsystems/rotatingintake`, `subsystems/extensionintake` | Slapdown or four-bar pivot, rack and pinion extension and both sets of rollers |
| `subsystems/shooter`, `subsystems/turret` | Flywheel recovery, hood angle, shot interpolation, turret wrap and single or dual encoder seeding |
| `subsystems/indexer`, `turretshooter`, `superstructure` | Spindexer and kicker, aiming while moving and coordinating the intake with the shooter |
| `subsystems/climber` | Loaded and unloaded gains, winch homing and an optional ratchet servo |
| `subsystems/canrange`, `subsystems/leds` | Debouncing a game piece sensor and picking which CANdle pattern takes priority |

The sample path is [ExampleShootAndPickup.traj](src/main/deploy/choreo/ExampleShootAndPickup.traj). Check the field, camera transforms and shot map before reusing any of the aiming examples.

### Shared code

- `StallDetector` checks current and velocity over time. We use that combination to tell when the elevator hits the bottom while homing.
- `PhoenixUtil` handles configuration and retries. `SysIdRoutine` runs quasistatic and dynamic tests with limit checks.
- `CrtSolver` works out the absolute angle from two encoders. `AllianceFlip` rotates coordinates for the red alliance.
- `Mechanism2dCompat` bridges the AdvantageKit 27 alpha 7 and AdvantageScope 27 alpha 6 mechanism formats.

If you're comparing versions of a snippet, check how the elevator is created. In the original version, `Robot` picks between `ElevatorIOTalonFX`, `ElevatorIOSim` and an empty `ElevatorIO`. In the version that calls `Elevator.createIO(mode)`, the same choice happens inside `Elevator`. That version uses a few more helpers from `lib`.

- `AxisIO`, `TalonAxisIO` and `SimAxisIO` use primitive SI values for a single axis.
- `PositionMechanism`, `RollerMechanism` and `MechanismUtil` share the state logic across mechanisms.
- `TalonSignals` batches status signals. `Rk4` reuses its integration buffers for coupled simulations.

## Replaying a log

Set `SIM_MODE` to `Mode.REPLAY` in [Constants.java](src/main/java/frc/robot/Constants.java) first. It's easy to miss that part. The Gradle flag turns off the simulation extensions, but the Java constant is what tells the robot code to read from the log.

```sh
./gradlew run -Preplay
```

Select your AdvantageKit log when prompted. Look for the copy with `_sim` added to the name. You can also run `./gradlew replayWatch` while iterating. Change `SIM_MODE` back to `Mode.SIM` when you're done.

## Versions in this checkout

| Component | Version |
|---|---|
| WPILib / GradleRIO | `2027.0.0-alpha-8` (Java 25, SystemCore) |
| Commands v3 | Bundled (`CommandsV3.json`) |
| AdvantageKit | `27.0.0-alpha-7` (`AdvantageKit.json`) |
| CTRE Phoenix 6 | `26.70.0-alpha-2` (Pro FOC, FusedCANcoder, Swerve, CANrange, CANdle) |
| LimelightLib 2 | `2.0.0-beta9-alpha7` (`LimelightLib-alpha7.json`) |
| PhotonLib | `dev-v2027.0.0-alpha-2-90-g36248706` (`photonlib.json` + `CameraServer.json` + `AprilTag.json`) |
| ChoreoLib | `2027.0.0-alpha-3` (`ChoreoLib2027Alpha.json`) |

## CAN IDs

Phoenix puts all the buses on one bus in simulation. Even though the drive is on `Comp` and the elevator is on `canivore`, giving a drive motor and an elevator motor the same ID would cause a conflict in sim. Keep the IDs unique for each device type.

| Subsystem | Bus | TalonFX IDs | Sensor / Other IDs |
|---|---|---|---|
| Drive (2026 Swerve) | `Comp` | 12–15, 22–25 | CANcoders 2–5, Pigeon2 60 |
| Elevator | `canivore` | 10, 11 | — |
| Arm | `canivore` | 17 | CANcoder 16 |
| Double Arm | `canivore` | 19, 20 | CANcoders 21, 23 |
| Rotating Intake | `canivore` | 27, 28 | CANcoder 26 |
| Extension Intake | `canivore` | 30, 31 | — |
| Shooter (Flywheel + Hood) | `canivore` | 35, 36, 37 | CANcoder 38 |
| Turret | `canivore` | 40 | CANcoders 41, 42 |
| Pivot Elevator | `canivore` | 45, 46, 48, 49, 50 | CANcoders 47, 51 |
| Indexer | `canivore` | 52, 53, 54 | — |
| Climber | `canivore` | 55, 56 | PWM 0 (ratchet servo) |
| Game Piece Sensor | `canivore` | — | CANrange 57 |
| LEDs | `canivore` | — | CANdle 58 |

The original [design notes and implementation plans](docs/superpowers) are still here if you want to see how the examples changed.
