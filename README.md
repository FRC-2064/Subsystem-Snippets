# FRC 2064 Subsystem Snippets

If you look at the two intakes in here, one rotates down to the floor and the other one slides straight out. Either way we still have to run the rollers, figure out if they're jammed and decide what to do when we let go of the trigger.

That's the idea behind this repo. You can take the parts that make sense for this year's robot and see how they work together in a running WPILib project. There are two intakes, two elevators and a handful of other mechanisms on the same controller, so the bindings here are for trying things out in sim.

See our [coding standards](CODING_STANDARDS.md) if you're adding an example.

## Where to start

1. Look at the [intake rollers](src/main/java/frc/robot/subsystems/rotatingIntakeSubsystem/IntakeRollers.java). What changes when we want to spit a piece out?
2. Try the [CANrange](src/main/java/frc/robot/subsystems/canRangeSubsystem/CanRange.java). How long does it have to see something before we say we have a piece?
3. Run the elevator in sim. Compare where we asked it to go with where it actually ended up.
4. Look at the [pivoting elevator](src/main/java/frc/robot/subsystems/pivotElevatorSubsystem/PivotElevator.java). Why would we want to retract it before we swing it?
5. Follow a request to shoot through [Superstructure](src/main/java/frc/robot/superstructure/Superstructure.java) and [TurretShooter](src/main/java/frc/robot/turretShooter/TurretShooter.java). What are we waiting on before we feed?
6. Find the same elevator goals in [Choreo + Vision Lineup](src/main/java/frc/robot/opmodes/auto/ChoreoVisionLineupAutoOpMode.java). We can ask the elevator to go to L4 in auto without ever touching a controller.

## Try the elevator

In 2025 we used a pivot arm to score coral on L1 through L3. We didn't build an elevator that year. This example lets us try a belt-driven elevator that can also reach L4.

Use Java 25. The build also runs Spotless, so it'll format the code for you.

```sh
./gradlew build
./gradlew run -PsimGui
```

Select **Elevator Demo**, put a controller on port 0 and enable teleop in sim. Press **Y** to go to L4. Hold the **right bumper** to go down to the coral station. When you let go, we should go right back to L4. Try it again with **B**. Where do we end up this time?

We have **A**, **B**, **X** and **Y** set up for L1 through L4. **D-pad down** stows the elevator.

If the elevator doesn't move, follow the button press.

1. [ElevatorDemoTeleopOpMode](src/main/java/frc/robot/opmodes/ElevatorDemoTeleopOpMode.java) calls `elevator.bind(controller.y(), Goal.L4)`.
2. [Elevator](src/main/java/frc/robot/subsystems/elevatorSubsystem/Elevator.java) sets the goal to L4. In this example that's 5 feet of carriage travel.
3. In AdvantageScope, look at `Elevator/Goal`, `Elevator/State` and `Elevator/Homed`. We can have L4 selected and still be driving down to find the bottom.
4. Under `RealOutputs`, graph `Elevator/TargetHeight` and `Elevator/Height` together. Both are in feet. We might pass through 5 feet on the way up and overshoot it. Watch when `Elevator/AtGoal` becomes true.

In **Default Teleop** the same buttons move both elevators. The demo only binds the straight elevator. We still construct all the mechanisms in [Robot](src/main/java/frc/robot/Robot.java), so the other mechanisms can still home when enabled.

## Try the other demos

All the [teleop examples](src/main/java/frc/robot/opmodes) use controller port 0. Press a button once to set a position. Where it says **hold**, watch what happens when you let go. D-pad down stows the arms, elevators, intakes and climber in their respective demos.

| Demo | What to try |
| --- | --- |
| Arm | A to intake, B for the subwoofer, X for the podium, Y for the amp |
| Double Arm | A and B pick up a cube or cone. X and Y score them up high. |
| Elevator / Pivot Elevator | A, B, X and Y for L1 through L4. Hold the right bumper for the coral station. Menu on the pivoting elevator goes to the floor. |
| Rotating Intake / Extension Intake | A deploys. B picks handoff or agitation. Hold the right trigger to deploy and intake. Hold the right bumper to feed or left bumper to eject. |
| Indexer | Hold the right bumper to feed or left bumper to eject. |
| Shooter | Hold the right trigger for the flywheel and left trigger for the hood. Watch each one reach its target. |
| Turret | Drive around the hub. Hold A to center the turret. |
| Turret Shooter | Hold the left trigger to aim or the right trigger to shoot. See what happens when we drive out of range. |
| Superstructure | Hold the right trigger to intake, right bumper to shoot or left bumper to spit the piece out. |
| Climber | Y deploys the hooks. Once they're up, A pulls them in. The sim models the unloaded winch. |
| CANrange | Hold A to put a simulated piece in front of the sensor. Look for `GamePieceSensor/Detected`. |
| LEDs | Hold A, B, X or Y to preview a piece, a fault, intaking or a completed climb. Watch `Leds/Pattern`. |
| Drive | Left stick to translate, right stick to turn. Hold the left stick button to lock the wheels in an X. |
| Vision | Hold the left bumper to aim using our field pose or the right trigger to use the camera directly. Hold the left trigger to approach the tag or the right bumper to aim at the hub while driving. |

In **Vision Demo**, hold X, B, Y or A to try a left branch, right branch, center algae or coral station offset from the nearest tag. Menu resets odometry if we have a recent vision measurement. We're trying REEFSCAPE offsets on the 2026 field. Check the field layout, tag IDs and camera positions when you copy this.

**Default Auto** asks for intake and shoot on a timer. If we start at the origin in sim, we're too far from the hub. Look for `NO_SHOT` under `TurretShooter/State`. **Choreo: Intake & Shoot** starts the intake at a marker and ends the path inside the [shot map](src/main/java/frc/robot/subsystems/shooterSubsystem/ShooterConstants.java). Watch when `Indexer/Goal` changes to `FEED`.

**Choreo + Vision Lineup** uses the nearer of two hub tags to finish the drive. Graph `VisionCommands/AlignTranslationError` in inches and `VisionCommands/Aligned`. We smooth out the camera noise and wait until we're within an inch and two degrees for a tenth of a second. If we can't line up in three seconds, we stop driving and bring the elevators back down.

For a headless run with the Driver Station bridge, use `./gradlew run`.

## Using part of this on the robot

I'd start with a new project for the season and copy over the mechanisms we're actually using. If we need an elevator, there's no reason to bring both intakes and a turret with it.

1. Copy the [elevatorSubsystem folder](src/main/java/frc/robot/subsystems/elevatorSubsystem). It has the goals, constants, IO interface, TalonFX code and sim.
2. From [lib](src/main/java/frc/robot/lib), bring over `PhoenixUtil`, `StallDetector`, `SysIdRoutine` and `Mechanism2dCompat`. Match `Mode`, `CAN.CANIVORE` and `LOOP_PERIOD` to your [robot constants](src/main/java/frc/robot/Constants.java). Check the [vendor dependencies](vendordeps) for Phoenix 6, AdvantageKit and Commands v3, including the AdvantageKit annotation processor in [build.gradle](build.gradle).
3. Create the elevator once with `Elevator.create(mode)` after starting the logger. In [Robot](src/main/java/frc/robot/Robot.java), look for the scheduler call in `robotPeriodic()`. That's what runs the elevator's periodic callback and polls the buttons.
4. Copy the bindings you want from the demo into your teleop OpMode. If the elevator has different scoring heights, change the goals in `Elevator`.
5. Go through [ElevatorConstants](src/main/java/frc/robot/subsystems/elevatorSubsystem/ElevatorConstants.java). Check the IDs, inversion, follower direction, gearing, belt pitch, pulley tooth count, travel, mass, current limits and gains. Make sure the homing voltage moves the carriage toward the bottom. We ignore the soft limits while homing.

Our example pulley has 28 teeth and the belt has a 5 mm pitch. Every time the pulley turns once, we move 140 mm of belt, or about 5.5 inches. We attached the carriage directly to the belt in this example. If you have multiple stages, measure how far the carriage actually moves in one turn.

### What else do I need to copy?

Start with the whole folder for the mechanism. Both intakes have their own copy of `IntakeRollers` so you can take either one. Keep the shared settings you use from [Constants](src/main/java/frc/robot/Constants.java) and grab these files from [lib](src/main/java/frc/robot/lib).

| Package | Helpers or other packages |
| --- | --- |
| Either elevator, either arm, either intake, climber, shooter | `PhoenixUtil`, `StallDetector`, `SysIdRoutine`, `Mechanism2dCompat` |
| Turret | Same four plus `CrtSolver` |
| Indexer | `PhoenixUtil`, `SysIdRoutine`, `Mechanism2dCompat` |
| CANrange or LEDs | `PhoenixUtil` |
| Drive | `SysIdRoutine` and the Tuner X settings for your chassis |
| Vision | Drive, the field layout, PhotonVision and LimelightLib |
| Auto | Drive, `AllianceFlip`, ChoreoLib and your trajectory files in `src/main/deploy/choreo` |

The [combined teleop](src/main/java/frc/robot/opmodes/DefaultTeleopOpMode.java) shows how to put these together. `turretShooter` uses the shooter, turret and indexer. We pass in the robot pose, field velocity and target from [Robot](src/main/java/frc/robot/Robot.java). `superstructure` adds the extension intake. If you're only taking the shooter, you can supply your own flywheel speed and hood angle with `setTrackingSupplier`.

### Characterizing a mechanism

[SysIdOpMode](src/main/java/frc/robot/opmodes/sysid/SysIdOpMode.java) is set up for the elevator. To copy it, change the class and file name, the name in `@Utility` and the routine you get from the mechanism. For the CTRE swerve routines, also start and stop CTRE's SignalLogger to capture the drive data.

Select **SysId: Elevator** and let it home. Hold **A** or **B** to ramp the voltage forward or backward. Hold **X** or **Y** for a step in either direction. Pressing the **right bumper** starts all four tests in sequence, even if you let go.

Use the [elevator model in SysId](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html) to get `S`, `G`, `V` and `A` from your robot. The gains in the example are starting values. [AdvantageKit logs the inputs in base units](https://docs.advantagekit.org/data-flow/recording-inputs/annotation-logging/), so `Elevator/Position` is in meters and `Elevator/Velocity` is in meters per second. If SysId reports gains in meters, multiply `V` and `A` by 0.3048 for our feet-based configuration. `S` and `G` stay the same.

We almost never use [integral gain](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/pidcontroller.html). If the carriage slowly drops when we're trying to hold it still, check how much voltage we're using to hold it up against gravity (`G`) first.

## Where to find things

The paths in this section are relative to [frc/robot](src/main/java/frc/robot).

| Package | Example |
| --- | --- |
| `subsystems/driveSubsystem` | Phoenix 6 swerve, field-centric drive, X-lock and vision timestamps |
| `subsystems/visionSubsystem` | Limelight 4 and PhotonVision inputs, simulated cameras, rejecting bad poses and aiming at a tag |
| `auto` | Choreo path following, alliance flipping, event markers, wheel forces and handing off to vision for the final lineup |
| `subsystems/elevatorSubsystem`, `subsystems/pivotElevatorSubsystem` | Homing a dual-Kraken elevator and sequencing a retract, swing and extension with a wrist |
| `subsystems/armSubsystem`, `subsystems/doubleArmSubsystem` | Single joint with a fused CANcoder, or shoulder and elbow with inverse kinematics and coupled gravity compensation |
| `subsystems/rotatingIntakeSubsystem`, `subsystems/extensionIntakeSubsystem` | Slapdown or four-bar pivot, rack and pinion extension and both sets of rollers |
| `subsystems/shooterSubsystem`, `subsystems/turretSubsystem` | Flywheel recovery, hood angle, shot interpolation, turret wrap and single or dual encoder seeding |
| `subsystems/indexerSubsystem`, `turretShooter`, `superstructure` | Spindexer and kicker, aiming while moving and coordinating the intake with the shooter |
| `subsystems/climberSubsystem` | Loaded and unloaded gains, winch homing and an optional ratchet servo |
| `subsystems/canRangeSubsystem`, `subsystems/ledsSubsystem` | Debouncing a game piece sensor and picking which CANdle pattern takes priority |

The sample path is [ExampleShootAndPickup.traj](src/main/deploy/choreo/ExampleShootAndPickup.traj). Check the field, camera transforms and shot map before reusing any of the aiming examples.

### Shared code

- `StallDetector` checks current and velocity over time. We use that combination to tell when the elevator hits the bottom while homing.
- `PhoenixUtil` handles configuration and retries. `SysIdRoutine` runs quasistatic and dynamic tests with limit checks.
- `CrtSolver` works out the absolute angle from two encoders. `AllianceFlip` rotates coordinates for the red alliance.
- `Mechanism2dCompat` bridges the AdvantageKit 27 alpha 7 and AdvantageScope 27 alpha 6 mechanism formats.

## Replaying a log

The mechanism IOs read their inputs from the log during replay. CTRE runs its own swerve odometry, so `Drive/Pose` is a logged output. Replaying the mechanism inputs won't recreate that drive pose.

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
