# Subsystem Snippets Phase 1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Post-implementation change (2026-11-01):** `ControlSender` was removed after this plan was executed. IOs call `setControl` directly every loop (Phoenix re-sends at `UpdateFreqHz`), requests take units directly (e.g. `withPosition(angle)`), and the `SETPOINT_DEADBAND`/`FEEDFORWARD_DEADBAND` constants, `getControlSends()`, and `ControlSends` logs are gone. The code in the repo is the source of truth; the code blocks below show the original plan.

**Goal:** Build seven state-machine-driven, AdvantageKit + Commands v3 mechanism snippets (elevator, single arm, double arm, rotating intake, extension intake, shooter, turret) on Krakens with FOC, plus a 2026-style superstructure example, on WPILib 2027 alpha.

**Architecture:** Each mechanism is a package with a units-typed constants file, an `@AutoLog` IO interface, a TalonFX IO, a sim IO that extends the TalonFX IO and drives `TalonFXSimState` from a WPILib physics model, and a `Mechanism` that owns its goal and runs a state machine from a `Scheduler.addPeriodic` callback. Control requests go through `ControlSender`, which only calls `setControl` when the request changes. Shared helpers live in `frc.robot.lib`.

**Tech Stack:** Java 25, WPILib/GradleRIO 2027.0.0-alpha-8, Commands v3, AdvantageKit 27.0.0-alpha-7, Phoenix 6 26.70.0-alpha-2.

**Spec:** `docs/superpowers/specs/2026-11-01-subsystem-snippets-phase1-design.md`

## Global Constraints

- WPILib / GradleRIO `2027.0.0-alpha-8`; Java 25; AdvantageKit `27.0.0-alpha-7`; Phoenix 6 `26.70.0-alpha-2`; Commands v3 vendordep from WPILib `v2027.0.0-alpha-8` (`artifactId: commandsv3-java`, `wpilibYear: 2027_alpha7`).
- All packages stay under `frc.robot`. Java packages from WPILib are `org.wpilib.*`.
- WPILib units types (`Distance`, `Angle`, `Voltage`, `Current`, `Time`, …) at every API boundary and in every constants file where a unit exists. Raw doubles only for unitless gains/ratios and inside math helpers.
- Every motor is a TalonFX (Kraken) with `EnableFOC = true`; closed loop is VoltageFOC only (`MotionMagicVoltage`, `VelocityVoltage`, `VoltageOut`).
- Every mechanism has forward and reverse quasistatic + dynamic SysId.
- No YAMS. No new unit tests (the scaffold's `RobotSimulationTest` is removed because the OpModes it constructs now require the `Robot` instance).
- Control requests are only sent on change (`ControlSender`); configs applied once at boot.
- Logging through AdvantageKit only (no SmartDashboard).
- Example games: Elevator 2025 Reefscape; Arm 2024 Crescendo; Double arm 2023 Charged Up; Rotating intake 2024 Crescendo; Extension intake, Shooter, Turret, Superstructure 2026 REBUILT.
- All gains, IDs, and setpoints are placeholders; each constants file says so.
- CAN IDs must be 0–62 (Phoenix 2027). Snippets use: elevator 10–11, arm 15–16, double arm 20–23, rotating intake 25–27, extension intake 30–31, shooter 35–38, turret 40–42.

## Building in this session

There is no system JDK. A portable JDK 25 is in the session scratchpad. Every build command in this plan is:

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets
export JAVA_HOME=/tmp/claude-1000/-home-levi-repos-robotics-Subsystem-Snippets/ff5d6909-53c9-4487-b7d4-72f2b59745cc/scratchpad/jdk
./gradlew build --console=plain
```

(Teams use the JDK installed with WPILib 2027; nothing in the repo depends on the scratchpad path.) Spotless runs on every compile and reformats code to Google Java Format; that is expected.

## Code conventions used by every mechanism

- Constants: `public final class XConstants` with a private constructor; `static import` it in the IO and mechanism classes.
- IO interface: `XIO` with nested `@AutoLog class XIOInputs`; every method has a no-op default so `new XIO() {}` is the replay IO. `getControlSends()` returns the `ControlSender` count.
- TalonFX IO: `protected` device fields so the sim IO can reach them; `final` request objects reused every call; status signals set to explicit rates then `optimizeBusUtilizationForAll`; one `BaseStatusSignal.refreshAll` per `updateInputs`; connection from `isConnected()`.
- Mechanism: `implements Mechanism`; `enum Goal`, `enum State`; constructor registers `periodic` with `getRegisteredScheduler().addPeriodic(...)`; `periodic` = update inputs → detectors → next state → apply output → alerts/logs. `setGoal` is the only way goals change (Superstructure calls it directly; commands call it inside coroutines). `atGoal()` is cleared on goal change so `goTo` never ends on a stale result.
- SysId: when a test ends the mechanism holds where it stopped (positional) or goes idle (velocity) until a new goal is set.

## File map

```
build.gradle, settings.gradle, .wpilib/wpilib_preferences.json, .gitignore      (Task 1)
vendordeps/AdvantageKit.json, Phoenix6-26.70.0-alpha-2.json, CommandsV3.json    (Task 1)
src/main/java/frc/robot/Main.java, Constants.java, Robot.java                    (Task 1, Robot finished in Task 10)
src/main/java/frc/robot/lib/{PhoenixUtil,ControlSender,StallDetector,CrtSolver,SysIdRoutine}.java (Task 2)
src/main/java/frc/robot/subsystems/elevator/*                                    (Task 3)
src/main/java/frc/robot/subsystems/arm/*                                         (Task 4)
src/main/java/frc/robot/subsystems/doublearm/*                                   (Task 5)
src/main/java/frc/robot/subsystems/rotatingintake/*                              (Task 6)
src/main/java/frc/robot/subsystems/extensionintake/*                             (Task 7)
src/main/java/frc/robot/subsystems/shooter/*                                     (Task 8)
src/main/java/frc/robot/subsystems/turret/*                                      (Task 9)
src/main/java/frc/robot/superstructure/Superstructure.java                       (Task 10)
src/main/java/frc/robot/opmodes/{DefaultTeleopOpMode,DefaultAutoOpMode}.java     (Task 10)
src/main/java/frc/robot/opmodes/sysid/*                                          (Task 10)
```

---

### Task 1: Migrate the build to WPILib 2027 alpha-8

**Files:**
- Replace: `build.gradle`, `settings.gradle`, `vendordeps/CommandsV3.json`
- Create: `.wpilib/wpilib_preferences.json`, `vendordeps/AdvantageKit.json`, `vendordeps/Phoenix6-26.70.0-alpha-2.json`
- Modify: `.gitignore`, `src/main/java/frc/robot/Main.java`, `src/main/java/frc/robot/Constants.java`, `src/main/java/frc/robot/Robot.java`
- Delete: `src/test/java/frc/robot/RobotSimulationTest.java`

**Interfaces:**
- Produces: `frc.robot.Constants.{Mode, CURRENT_MODE, LOOP_PERIOD (Time), CAN.SYSTEMCORE (CANBus), CAN.CANIVORE (CANBus), TUNING_MODE}`; `frc.robot.Robot extends LoggedOpModeRobot` whose `robotPeriodic()` runs `Scheduler.getDefault().run()`.

- [ ] **Step 1: Fetch vendordeps**

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets
curl -sL -o vendordeps/AdvantageKit.json https://github.com/Mechanical-Advantage/AdvantageKit/releases/download/v27.0.0-alpha-7/AdvantageKit.json
curl -sL -o vendordeps/Phoenix6-26.70.0-alpha-2.json https://raw.githubusercontent.com/wpilibsuite/vendor-json-repo/main/2027_alpha7/Phoenix6-26.70.0-alpha-2.json
curl -sL -o vendordeps/CommandsV3.json https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2027.0.0-alpha-8/commandsv3/CommandsV3.json
grep -h '"version"\|wpilibYear\|artifactId' vendordeps/*.json
```

Expected: AdvantageKit `27.0.0-alpha-7`, Phoenix `26.70.0-alpha-2`, Commands v3 `commandsv3-java` with `2027_alpha7`.

- [ ] **Step 2: Replace `build.gradle`** (AdvantageKit 2027 skeleton template, main class and gversion package changed to `frc.robot`)

File: `build.gradle`
```groovy
plugins {
    id "java"
    id "application"
    id "org.wpilib.GradleRIO" version "2027.0.0-alpha-8"
    id "com.peterabeles.gversion" version "1.10"
    id "com.diffplug.spotless" version "8.6.0"
}

java {
    sourceCompatibility = JavaVersion.VERSION_25
    targetCompatibility = JavaVersion.VERSION_25
}

def ROBOT_MAIN_CLASS = "frc.robot.Main"

// Define my targets (SystemCore) and artifacts (deployable files)
// This is added by GradleRIO's backing project DeployUtils.
deploy {
    targets {
        systemcore(getTargetTypeClass('SystemCore')) {
            // Team number is loaded either from the .wpilib/wpilib_preferences.json
            // or from command line. If not found an exception will be thrown.
            team = project.wpilib.getTeamNumber()
            // Use the default systemcore host name. This must be called after setting team
            useDefaultSystemcoreHostName()
            debug = project.wpilib.getDebugOrDefault(false)

            artifacts {
                wpilibJava(getArtifactTypeClass('WPILibJavaArtifact')) {
                    // Set to true to use debug including JNI, which will drastically impact performance.
                    debugJni = false
                }

                // Static files artifact
                wpilibStaticFileDeploy(getArtifactTypeClass('FileTreeArtifact')) {
                    files = project.fileTree('src/main/deploy')
                    directory = '/home/systemcore/deploy'
                    deleteOldFiles = false
                }
            }
        }
    }
}

def deployArtifact = deploy.targets.systemcore.artifacts.wpilibJava

// Set to true to use debug for simulation including JNI
wpi.java.runSimWithDebugJni = false

// Set this to true to enable desktop support.
def includeDesktopSupport = true

// Configuration for AdvantageKit
task(replayWatch, type: JavaExec) {
    mainClass = "org.littletonrobotics.junction.ReplayWatch"
    classpath = sourceSets.main.runtimeClasspath
}

dependencies {
    annotationProcessor wpi.java.deps.wpilibAnnotations()
    implementation wpi.java.deps.wpilib()
    implementation wpi.java.vendor.java()

    systemcoreDebug wpi.java.deps.wpilibJniDebug(wpi.platforms.systemcore)
    systemcoreDebug wpi.java.vendor.jniDebug(wpi.platforms.systemcore)

    systemcoreRelease wpi.java.deps.wpilibJniRelease(wpi.platforms.systemcore)
    systemcoreRelease wpi.java.vendor.jniRelease(wpi.platforms.systemcore)

    nativeDebug wpi.java.deps.wpilibJniDebug(wpi.platforms.desktop)
    nativeDebug wpi.java.vendor.jniDebug(wpi.platforms.desktop)
    simulationDebug wpi.sim.enableDebug()

    nativeRelease wpi.java.deps.wpilibJniRelease(wpi.platforms.desktop)
    nativeRelease wpi.java.vendor.jniRelease(wpi.platforms.desktop)
    simulationRelease wpi.sim.enableRelease()

    testImplementation 'org.junit.jupiter:junit-jupiter:5.10.1'
    testRuntimeOnly 'org.junit.platform:junit-platform-launcher'

    def akitJson = new groovy.json.JsonSlurper().parseText(new File(projectDir.getAbsolutePath() + "/vendordeps/AdvantageKit.json").text)
    annotationProcessor "org.littletonrobotics.akit:akit-autolog:$akitJson.version"
}

test {
    useJUnitPlatform()
    systemProperty 'junit.jupiter.extensions.autodetection.enabled', 'true'
}

// The sim GUI is *disabled* by default to support running AdvantageKit log replay,
// which requires that all HAL sim extensions be disabled.
wpi.sim.addGui().defaultEnabled = false
wpi.sim.addDriverstation()

application.mainClass = ROBOT_MAIN_CLASS

deployArtifact.configureApplication(application)
wpi.java.configureApplication(application)
wpi.java.configureTestTasks(test)

jar {
    from('src') { into 'backup/src' }
    from('vendordeps') { into 'backup/vendordeps' }
    from('build.gradle') { into 'backup' }
}

// Configure string concat to always inline compile
tasks.withType(JavaCompile) {
    options.compilerArgs.add '-XDstringConcat=inline'
}

// Create version file
project.compileJava.dependsOn(createVersionFile)
gversion {
    srcDir       = "src/main/java/"
    classPackage = "frc.robot"
    className    = "BuildConstants"
    dateFormat   = "yyyy-MM-dd HH:mm:ss z"
    timeZone     = "America/New_York"
    indent       = "  "
}

// Create commit with working changes on event branches
tasks.register("eventDeploy") {
    doLast {
        if (project.gradle.startParameter.taskNames.any({ it.toLowerCase().contains("deploy") })) {
            def branchPrefix = "event"
            def branch = providers.exec {
                workingDir(projectDir)
                commandLine 'git', 'branch', '--show-current'
            }.standardOutput.asText.get().trim()
            def commitMessage = "Update at \"${new Date().toString()}\""

            if (branch.startsWith(branchPrefix)) {
                providers.exec {
                    workingDir(projectDir)
                    commandLine 'git', 'add', '-A'
                }.result.get()
                providers.exec {
                    workingDir(projectDir)
                    commandLine 'git', 'commit', '-m', commitMessage
                    ignoreExitValue = true
                }.result.get()

                println "Committed to '$branch' with message '$commitMessage'"
            }
        }
    }
}
createVersionFile.dependsOn(eventDeploy)

// Spotless formatting
project.compileJava.dependsOn(spotlessApply)
spotless {
    java {
        target fileTree(".") {
            include "**/*.java"
            exclude "**/build/**", "**/build-*/**"
        }
        toggleOffOn()
        googleJavaFormat()
        removeUnusedImports()
        trimTrailingWhitespace()
        endWithNewline()
    }
    groovyGradle {
        target fileTree(".") {
            include "**/*.gradle"
            exclude "**/build/**", "**/build-*/**"
        }
        greclipse()
        leadingTabsToSpaces(4)
        trimTrailingWhitespace()
        endWithNewline()
    }
    json {
        target fileTree(".") {
            include "**/*.json"
            exclude "**/build/**", "**/build-*/**", ".wpilib/**"
        }
        gson().indentWithSpaces(2)
    }
    format "misc", {
        target fileTree(".") {
            include "**/*.md", "**/.gitignore"
            exclude "**/build/**", "**/build-*/**"
        }
        trimTrailingWhitespace()
        leadingTabsToSpaces(2)
        endWithNewline()
    }
}
```

- [ ] **Step 3: Replace `settings.gradle` and add WPILib preferences**

File: `settings.gradle`
```groovy
import org.gradle.internal.os.OperatingSystem

pluginManagement {
    repositories {
        String wpilibYear = '2027_alpha7'
        File wpilibHome
        def os = OperatingSystem.current()
        if (os.isWindows()) {
            String publicFolder = System.getenv('PUBLIC')
            if (publicFolder == null) {
                publicFolder = "C:\\Users\\Public"
            }
            def homeRoot = new File(publicFolder, "wpilib")
            wpilibHome = new File(homeRoot, wpilibYear)
        } else if (os.isLinux()) {
            String xdgDataHome = System.getenv('XDG_DATA_HOME')
            if (xdgDataHome == null || xdgDataHome.trim().isEmpty() || !new File(xdgDataHome).isAbsolute()) {
                xdgDataHome = new File(System.getProperty("user.home"), ".local/share").getPath()
            }
            def homeRoot = new File(xdgDataHome, "wpilib")
            wpilibHome = new File(homeRoot, wpilibYear)
        } else {
            def userFolder = System.getProperty("user.home")
            def homeRoot = new File(userFolder, ".wpilib")
            wpilibHome = new File(homeRoot, wpilibYear)
        }
        def wpilibHomeMaven = new File(wpilibHome, 'maven')
        maven {
            name = 'wpilibHome'
            url = wpilibHomeMaven
        }
        mavenLocal()
        gradlePluginPortal()
    }
}

Properties props = System.getProperties();
props.setProperty("org.gradle.internal.native.headers.unresolved.dependencies.ignore", "true");

rootProject.name = "Subsystem-Snippets"
```

File: `.wpilib/wpilib_preferences.json`
```json
{
  "enableCppIntellisense": false,
  "currentLanguage": "java",
  "projectYear": "2027_alpha7",
  "teamNumber": 2064
}
```

- [ ] **Step 4: Ignore generated files** — append to `.gitignore`:

```
# Generated by gversion on every build
src/main/java/frc/robot/BuildConstants.java

# Simulation output
ctre_sim/
simgui*.json
networktables.json
```

- [ ] **Step 5: Update `Main`, `Constants`, `Robot`**

File: `src/main/java/frc/robot/Main.java`
```java
package frc.robot;

import org.wpilib.framework.RobotBase;

/**
 * Do NOT add any static variables to this class, or any initialization at all. Unless you know what
 * you are doing, do not modify this file except to change the parameter class to the startRobot
 * call.
 */
public final class Main {
  private Main() {}

  /** Main initialization function. Do not perform any initialization here. */
  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
```

File: `src/main/java/frc/robot/Constants.java`
```java
package frc.robot;

import static org.wpilib.units.Units.Milliseconds;

import com.ctre.phoenix6.CANBus;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Time;

/**
 * Robot-wide constants: execution mode, loop period, and CAN buses.
 *
 * <p>Mechanism constants live next to each mechanism (for example {@code ElevatorConstants}) so a
 * snippet can be copied into another robot with its constants.
 */
public final class Constants {
  private Constants() {}

  /** Execution mode of the robot project. */
  public enum Mode {
    /** Running on a physical robot. */
    REAL,

    /** Running a physics simulation. */
    SIM,

    /** Replaying from an AdvantageKit log file. */
    REPLAY
  }

  /** Mode used when not on a real robot. Change to {@link Mode#REPLAY} to replay a log. */
  public static final Mode SIM_MODE = Mode.SIM;

  /** Current robot execution mode. */
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

  /** Main loop period. Physics sims step by this amount each loop. */
  public static final Time LOOP_PERIOD = Milliseconds.of(20);

  /** CAN buses. */
  public static final class CAN {
    private CAN() {}

    /** Systemcore built-in CAN port 0. */
    public static final CANBus SYSTEMCORE = new CANBus(CANPort.CAN_S0);

    /** CANivore, by name. */
    public static final CANBus CANIVORE = new CANBus("canivore");
  }

  /** Global telemetry tuning flag (disable during competition for optimal loop timing). */
  public static final boolean TUNING_MODE = true;
}
```

File: `src/main/java/frc/robot/Robot.java`
```java
package frc.robot;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

/**
 * Robot entry point. Starts AdvantageKit logging and runs the Commands v3 scheduler.
 *
 * <p>OpModes in {@code frc.robot.opmodes} (and subpackages) are discovered automatically from
 * their annotations and receive this instance in their constructor.
 */
public class Robot extends LoggedOpModeRobot {
  public Robot() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    switch (Constants.CURRENT_MODE) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }

    Logger.start();
  }

  @Override
  public void robotPeriodic() {
    // Runs mechanism periodic callbacks, polls triggers, and resumes command coroutines.
    Scheduler.getDefault().run();
  }
}
```

- [ ] **Step 6: Remove the scaffold test**

```bash
git rm src/test/java/frc/robot/RobotSimulationTest.java
```

- [ ] **Step 7: Build**

Run the build command from "Building in this session".
Expected: `BUILD SUCCESSFUL`. If a 2027 API name differs from this plan, fix it to match the jar (check with `javap`) and note it in the commit message.

- [ ] **Step 8: Commit**

```bash
git add -A
git commit -m "build: migrate to WPILib 2027 alpha-8, AdvantageKit and Phoenix 6 alpha vendordeps"
```

---

### Task 2: Shared library (`frc.robot.lib`)

**Files:**
- Create: `src/main/java/frc/robot/lib/PhoenixUtil.java`, `ControlSender.java`, `StallDetector.java`, `CrtSolver.java`, `SysIdRoutine.java`

**Interfaces:**
- Produces:
  - `PhoenixUtil.applyConfig(TalonFX, TalonFXConfiguration)`, `PhoenixUtil.applyConfig(CANcoder, CANcoderConfiguration)`, `PhoenixUtil.tryUntilOk(Supplier<StatusCode>)`
  - `new ControlSender(TalonFX)`; `boolean send(ControlRequest, double... key)` (exact compare); `boolean sendIfMoved(ControlRequest, double[] deadbands, double... key)`; `void invalidate()`; `long getSendCount()`
  - `new StallDetector(Current threshold, Time debounce)`; `boolean update(Current statorCurrent, boolean barelyMoving)`; `void reset()`
  - `CrtSolver.Config(double ratioA, double ratioB, Angle min, Angle max, Angle matchTolerance)`; `static Optional<Angle> CrtSolver.solve(Config, Angle absA, Angle absB)`
  - `SysIdRoutine.Direction {FORWARD, REVERSE}`; `SysIdRoutine.Config(Velocity<VoltageUnit> rampRate, Voltage stepVoltage, Time timeout)`; `new SysIdRoutine(String name, Mechanism, Consumer<Voltage> drive, Runnable stop, Predicate<Direction> atLimit, Config)`; `Command quasistatic(Direction)`, `Command dynamic(Direction)`, `Command all()`

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/lib/PhoenixUtil.java`
```java
package frc.robot.lib;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.function.Supplier;

/** Helpers for configuring CTRE devices once at boot. */
public final class PhoenixUtil {
  private static final int MAX_ATTEMPTS = 5;
  private static final double CONFIG_TIMEOUT_SECONDS = 0.25;

  private PhoenixUtil() {}

  /** Runs a device call until it succeeds or the attempts run out. */
  public static StatusCode tryUntilOk(Supplier<StatusCode> call) {
    StatusCode status = StatusCode.OK;
    for (int i = 0; i < MAX_ATTEMPTS; i++) {
      status = call.get();
      if (status.isOK()) {
        break;
      }
    }
    return status;
  }

  /** Applies a full TalonFX configuration, retrying on failure. */
  public static StatusCode applyConfig(TalonFX motor, TalonFXConfiguration config) {
    return tryUntilOk(() -> motor.getConfigurator().apply(config, CONFIG_TIMEOUT_SECONDS));
  }

  /** Applies a full CANcoder configuration, retrying on failure. */
  public static StatusCode applyConfig(CANcoder encoder, CANcoderConfiguration config) {
    return tryUntilOk(() -> encoder.getConfigurator().apply(config, CONFIG_TIMEOUT_SECONDS));
  }
}
```

File: `src/main/java/frc/robot/lib/ControlSender.java`
```java
package frc.robot.lib;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.TalonFX;

/**
 * Sends control requests to a TalonFX only when they change.
 *
 * <p>Phoenix 6 re-sends the last control request in the background at the request's UpdateFreqHz
 * (100 Hz by default), so robot code only needs to call {@code setControl} when the request type
 * or its setpoint changes. A request is identified by its type plus a list of key values (the
 * setpoints that matter); it is transmitted when the type changes or a key value moves.
 */
public final class ControlSender {
  private static final double[] EXACT = {};

  private final TalonFX motor;
  private Class<?> lastType = null;
  private double[] lastKey = EXACT;
  private long sendCount = 0;

  public ControlSender(TalonFX motor) {
    this.motor = motor;
  }

  /**
   * Sends the request if its type changed or any key value changed at all.
   *
   * @param request request to send (a reused, mutated instance is fine)
   * @param key the setpoint values that identify this request
   * @return whether the request was transmitted
   */
  public boolean send(ControlRequest request, double... key) {
    return sendIfMoved(request, EXACT, key);
  }

  /**
   * Sends the request if its type changed or any key value moved by more than its deadband.
   *
   * @param request request to send (a reused, mutated instance is fine)
   * @param deadbands per-key deadband; keys without an entry use an exact comparison
   * @param key the setpoint values that identify this request
   * @return whether the request was transmitted
   */
  public boolean sendIfMoved(ControlRequest request, double[] deadbands, double... key) {
    if (request.getClass() == lastType && !changed(deadbands, key)) {
      return false;
    }
    motor.setControl(request);
    lastType = request.getClass();
    lastKey = key.clone();
    sendCount++;
    return true;
  }

  /** Forces the next send to transmit. */
  public void invalidate() {
    lastType = null;
  }

  /** Total number of requests transmitted since boot. */
  public long getSendCount() {
    return sendCount;
  }

  private boolean changed(double[] deadbands, double[] key) {
    if (key.length != lastKey.length) {
      return true;
    }
    for (int i = 0; i < key.length; i++) {
      double deadband = i < deadbands.length ? deadbands[i] : 0.0;
      if (Math.abs(key[i] - lastKey[i]) > deadband) {
        return true;
      }
    }
    return false;
  }
}
```

File: `src/main/java/frc/robot/lib/StallDetector.java`
```java
package frc.robot.lib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;

/**
 * Detects a stall: stator current above a threshold while the mechanism is barely moving, held for
 * a debounce time. Used for current-based homing, jam detection, and game piece detection.
 */
public final class StallDetector {
  private final Current currentThreshold;
  private final Debouncer debouncer;

  public StallDetector(Current currentThreshold, Time debounceTime) {
    this.currentThreshold = currentThreshold;
    this.debouncer = new Debouncer(debounceTime.in(Seconds));
  }

  /**
   * @param statorCurrent measured stator current (either sign)
   * @param barelyMoving whether the mechanism speed is below the caller's stall speed
   * @return true once the stall condition has held for the debounce time
   */
  public boolean update(Current statorCurrent, boolean barelyMoving) {
    return debouncer.calculate(
        statorCurrent.abs(Amps) >= currentThreshold.in(Amps) && barelyMoving);
  }

  /** Clears the debounce so a new detection must hold for the full time. */
  public void reset() {
    debouncer.calculate(false);
  }
}
```

File: `src/main/java/frc/robot/lib/CrtSolver.java`
```java
package frc.robot.lib;

import static org.wpilib.units.Units.Rotations;

import java.util.Optional;
import org.wpilib.units.measure.Angle;

/**
 * Absolute mechanism angle from two absolute encoders geared at different ratios (the "Chinese
 * Remainder Theorem" trick).
 *
 * <p>Every mechanism angle in range that agrees with encoder A is tried; the one whose predicted
 * encoder B reading is closest to the measured value wins. The result is rejected when the best
 * match is worse than the tolerance, or when a second candidate is also within tolerance
 * (ambiguous). Ratios are encoder rotations per mechanism rotation and must be positive; fix
 * direction with each CANcoder's SensorDirection.
 *
 * <p>Example: 13T and 14T encoder gears on an 80T drive gear give ratios 80/13 and 80/14. The pair
 * of readings repeats every 2.275 mechanism rotations, and adjacent candidates differ by 0.071
 * encoder B rotations, so the match tolerance must stay well under 0.035 rotations.
 */
public final class CrtSolver {
  /**
   * @param ratioA encoder A rotations per mechanism rotation
   * @param ratioB encoder B rotations per mechanism rotation
   * @param min lowest reachable mechanism angle
   * @param max highest reachable mechanism angle
   * @param matchTolerance largest allowed encoder B error, in encoder B rotations
   */
  public record Config(double ratioA, double ratioB, Angle min, Angle max, Angle matchTolerance) {}

  private CrtSolver() {}

  /**
   * @param absA encoder A absolute position with its offset applied (any wrap convention)
   * @param absB encoder B absolute position with its offset applied (any wrap convention)
   * @return the mechanism angle, or empty if there is no unique match
   */
  public static Optional<Angle> solve(Config config, Angle absA, Angle absB) {
    double a = wrap01(absA.in(Rotations));
    double b = wrap01(absB.in(Rotations));
    double minRot = config.min().in(Rotations);
    double maxRot = config.max().in(Rotations);
    double tolerance = config.matchTolerance().in(Rotations);

    // At mechanism angle (a + k) / ratioA, encoder A has turned a + k rotations.
    int kMin = (int) Math.floor(minRot * config.ratioA() - a);
    int kMax = (int) Math.ceil(maxRot * config.ratioA() - a);

    double bestError = Double.POSITIVE_INFINITY;
    double secondError = Double.POSITIVE_INFINITY;
    double bestAngle = 0.0;
    for (int k = kMin; k <= kMax; k++) {
      double angle = (a + k) / config.ratioA();
      if (angle < minRot || angle > maxRot) {
        continue;
      }
      double error = circularError(wrap01(angle * config.ratioB()), b);
      if (error < bestError) {
        secondError = bestError;
        bestError = error;
        bestAngle = angle;
      } else if (error < secondError) {
        secondError = error;
      }
    }

    if (bestError > tolerance || secondError <= tolerance) {
      return Optional.empty();
    }
    return Optional.of(Rotations.of(bestAngle));
  }

  private static double wrap01(double rotations) {
    return rotations - Math.floor(rotations);
  }

  private static double circularError(double x, double y) {
    double difference = Math.abs(x - y);
    return Math.min(difference, 1.0 - difference);
  }
}
```

File: `src/main/java/frc/robot/lib/SysIdRoutine.java`
```java
package frc.robot.lib;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;
import java.util.function.DoubleFunction;
import java.util.function.Predicate;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.Timer;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

/**
 * Commands v3 version of WPILib's SysIdRoutine (v3 does not ship one).
 *
 * <p>Each test is a command requiring the mechanism. The test state is logged to {@code
 * <name>/SysIdState} through AdvantageKit, and position/velocity/voltage come from the mechanism's
 * logged IO inputs, so the AdvantageKit log loads directly into the SysId tool.
 */
public final class SysIdRoutine {
  /** Test direction. Forward is positive voltage. */
  public enum Direction {
    FORWARD,
    REVERSE
  }

  /**
   * @param rampRate quasistatic voltage ramp rate
   * @param stepVoltage dynamic test step voltage
   * @param timeout longest a single test may run
   */
  public record Config(Velocity<VoltageUnit> rampRate, Voltage stepVoltage, Time timeout) {}

  private static final Time PAUSE_BETWEEN_TESTS = Seconds.of(1.0);

  private final String name;
  private final Mechanism mechanism;
  private final Consumer<Voltage> drive;
  private final Runnable stop;
  private final Predicate<Direction> atLimit;
  private final Config config;

  /**
   * @param name log prefix, normally the mechanism name
   * @param mechanism mechanism the tests require
   * @param drive applies a test voltage; the mechanism treats the first call as the test starting
   * @param stop called once when a test ends for any reason
   * @param atLimit true when the mechanism must not travel further in a direction; a test in that
   *     direction ends (or never starts)
   */
  public SysIdRoutine(
      String name,
      Mechanism mechanism,
      Consumer<Voltage> drive,
      Runnable stop,
      Predicate<Direction> atLimit,
      Config config) {
    this.name = name;
    this.mechanism = mechanism;
    this.drive = drive;
    this.stop = stop;
    this.atLimit = atLimit;
    this.config = config;
  }

  /** Voltage ramps up at the configured rate. */
  public Command quasistatic(Direction direction) {
    double sign = direction == Direction.FORWARD ? 1.0 : -1.0;
    double voltsPerSecond = config.rampRate().baseUnitMagnitude();
    return test(
        direction == Direction.FORWARD
            ? SysIdRoutineLog.State.QUASISTATIC_FORWARD
            : SysIdRoutineLog.State.QUASISTATIC_REVERSE,
        direction,
        seconds -> Volts.of(sign * voltsPerSecond * seconds));
  }

  /** Voltage steps straight to the configured step voltage. */
  public Command dynamic(Direction direction) {
    double sign = direction == Direction.FORWARD ? 1.0 : -1.0;
    Voltage step = Volts.of(sign * config.stepVoltage().in(Volts));
    return test(
        direction == Direction.FORWARD
            ? SysIdRoutineLog.State.DYNAMIC_FORWARD
            : SysIdRoutineLog.State.DYNAMIC_REVERSE,
        direction,
        seconds -> step);
  }

  /**
   * All four tests back to back. Directions alternate so positional mechanisms reposition
   * themselves between tests; between tests the mechanism holds where the last test stopped.
   */
  public Command all() {
    return Command.sequence(
            quasistatic(Direction.FORWARD),
            pause(),
            quasistatic(Direction.REVERSE),
            pause(),
            dynamic(Direction.FORWARD),
            pause(),
            dynamic(Direction.REVERSE))
        .named(name + " SysId All");
  }

  private Command pause() {
    return Command.waitFor(PAUSE_BETWEEN_TESTS).named(name + " SysId Pause");
  }

  private Command test(
      SysIdRoutineLog.State state, Direction direction, DoubleFunction<Voltage> voltageAtTime) {
    return mechanism
        .run(
            coroutine -> {
              Timer timer = new Timer();
              timer.start();
              while (!timer.hasElapsed(config.timeout()) && !atLimit.test(direction)) {
                drive.accept(voltageAtTime.apply(timer.get()));
                Logger.recordOutput(name + "/SysIdState", state.toString());
                coroutine.yield();
              }
            })
        .whenExited(
            () -> {
              stop.run();
              Logger.recordOutput(name + "/SysIdState", SysIdRoutineLog.State.NONE.toString());
            })
        .named(name + " SysId " + state);
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/lib
git commit -m "feat(lib): add ControlSender, StallDetector, CrtSolver, SysIdRoutine, PhoenixUtil"
```

---
### Task 3: Elevator (2025 Reefscape) — reference mechanism

**Files:**
- Create: `src/main/java/frc/robot/subsystems/elevator/ElevatorConstants.java`, `ElevatorIO.java`, `ElevatorIOTalonFX.java`, `ElevatorIOSim.java`, `Elevator.java`

**Interfaces:**
- Consumes: Task 2 `ControlSender`, `PhoenixUtil`, `StallDetector`, `SysIdRoutine`; Task 1 `Constants.CAN`, `Constants.LOOP_PERIOD`.
- Produces: `new Elevator(ElevatorIO)`; `Elevator.Goal {STOW, CORAL_STATION, PROCESSOR, L1, L2, L3, L4, LOWER_ALGAE, UPPER_ALGAE, BARGE, TRACKING}`; `Elevator.State {DISABLED, FAULT, HOMING, MOVING, AT_GOAL, JAMMED, SYSID}`; `void setGoal(Goal)`, `void setTrackingSupplier(Supplier<Distance>)`, `Goal getGoal()`, `State getState()`, `boolean atGoal()`, `Distance getHeight()`, `SysIdRoutine getSysIdRoutine()`, `Command goTo(Goal)`, `Command hold(Goal)`, `Command rehome()`, `Command sysIdQuasistatic(Direction)`, `Command sysIdDynamic(Direction)`, `Command sysIdAll()`. IO classes `ElevatorIOTalonFX`, `ElevatorIOSim`, replay `new ElevatorIO() {}`.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/elevator/ElevatorConstants.java`
```java
package frc.robot.subsystems.elevator;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Elevator constants, sized for a 2025 Reefscape two-motor elevator.
 *
 * <p>PLACEHOLDER VALUES: every ID, ratio, gain, and limit here must be measured or tuned on the
 * real robot (gains from SysId).
 */
public final class ElevatorConstants {
  private ElevatorConstants() {}

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int LEADER_ID = 10;
  public static final int FOLLOWER_ID = 11;
  public static final boolean LEADER_INVERTED = false;
  /** Whether the follower spins opposite the leader. */
  public static final boolean FOLLOWER_OPPOSED = true;

  // Geometry
  /** Motor rotations per drum rotation. */
  public static final double GEAR_RATIO = 5.0;

  public static final Distance DRUM_RADIUS = Inches.of(0.875);
  /** Carriage travel per carriage-stage rigging ratio (2 for a cascade second stage, etc.). */
  public static final double RIGGING_RATIO = 1.0;
  /** Carriage travel per drum rotation. */
  public static final Distance DISTANCE_PER_ROTATION =
      Meters.of(2.0 * Math.PI * DRUM_RADIUS.in(Meters) * RIGGING_RATIO);

  public static final Distance MIN_HEIGHT = Inches.of(0.0);
  public static final Distance MAX_HEIGHT = Inches.of(72.0);

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(80.0);
  public static final Current SUPPLY_LIMIT = Amps.of(60.0);

  // Slot 0 gains. The Talon's position unit is meters of carriage travel (see ElevatorIOTalonFX).
  public static final double KS = 0.10; // volts
  public static final double KG = 0.35; // volts
  public static final double KV = 4.0; // volts per (m/s)
  public static final double KA = 0.10; // volts per (m/s^2)
  public static final double KP = 40.0; // volts per m
  public static final double KD = 1.0; // volts per (m/s)

  // Motion Magic
  public static final LinearVelocity CRUISE_VELOCITY = MetersPerSecond.of(2.5);
  public static final LinearAcceleration ACCELERATION = MetersPerSecondPerSecond.of(8.0);

  // State machine
  public static final Distance TOLERANCE = Inches.of(0.5);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
  /** A new setpoint is only sent once the target moves at least this far. */
  public static final Distance SETPOINT_DEADBAND = Inches.of(0.05);
  /** Longest a fixed-goal move may take before the elevator is declared jammed. */
  public static final Time MOVE_TIMEOUT = Seconds.of(3.0);
  /** Below this speed the carriage counts as stalled. */
  public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.5);

  public static final Current JAM_CURRENT = Amps.of(70.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Homing (drive down into the bottom hardstop until it stalls)
  public static final Voltage HOMING_VOLTAGE = Volts.of(-1.5);
  public static final Current HOMING_CURRENT = Amps.of(25.0);
  public static final Time HOMING_DEBOUNCE = Seconds.of(0.25);
  public static final Time HOMING_TIMEOUT = Seconds.of(4.0);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(10.0));
  /** Tests stop this far from either end of travel. */
  public static final Distance SYSID_LIMIT_MARGIN = Inches.of(4.0);

  // Simulation
  public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final Mass CARRIAGE_MASS = Pounds.of(15.0);
}
```

File: `src/main/java/frc/robot/subsystems/elevator/ElevatorIO.java`
```java
package frc.robot.subsystems.elevator;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Elevator hardware abstraction. The default methods do nothing, which is the replay IO. */
public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    /** True when the leader rebooted since the last loop; its position is no longer valid. */
    public boolean leaderReset = false;

    public Distance position = Meters.zero();
    public LinearVelocity velocity = MetersPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** Motion Magic to a height. Only sent when the height moves past the setpoint deadband. */
  default void setPosition(Distance height) {}

  /** Open-loop voltage, optionally ignoring the soft limits (homing). */
  default void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  /** Neutral output (brake mode holds the carriage). */
  default void stop() {}

  /** Tells the motor where the carriage is (after homing). */
  default void resetPosition(Distance height) {}

  /** Control requests sent since boot. */
  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/elevator/ElevatorIOTalonFX.java`
```java
package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.ElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Elevator on a leader and follower Kraken using Motion Magic with FOC.
 *
 * <p>The sensor-to-mechanism ratio makes the Talon's "rotations" equal meters of carriage travel,
 * so gains, Motion Magic limits, and soft limits are all in meters.
 */
public class ElevatorIOTalonFX implements ElevatorIO {
  protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
  protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(leader);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Meters)};

  private final StatusSignal<Angle> position = leader.getPosition();
  private final StatusSignal<AngularVelocity> velocity = leader.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = leader.getDeviceTemp();

  public ElevatorIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        LEADER_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kG = KG;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(MetersPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(MetersPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_HEIGHT.in(Meters);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_HEIGHT.in(Meters);
    PhoenixUtil.applyConfig(leader, config);

    // The follower's own position is never reset, so it must not enforce soft limits.
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
    PhoenixUtil.applyConfig(follower, config);

    // Sent once; Phoenix keeps re-sending it in the background.
    follower.setControl(
        new Follower(
            LEADER_ID,
            FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    // The follower mirrors the leader's output signals; keep them alive.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, leader.getDutyCycle(), leader.getTorqueCurrent());
    ParentDevice.optimizeBusUtilizationForAll(leader, follower);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.leaderConnected = leader.isConnected();
    inputs.followerConnected = follower.isConnected();
    inputs.leaderReset = leader.hasResetOccurred();
    inputs.position = Meters.of(position.getValueAsDouble());
    inputs.velocity = MetersPerSecond.of(velocity.getValueAsDouble());
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Distance height) {
    double meters = height.in(Meters);
    sender.sendIfMoved(positionRequest.withPosition(meters), positionDeadbands, meters);
  }

  @Override
  public void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    sender.send(
        voltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits),
        voltage.in(Volts),
        ignoreSoftLimits ? 1.0 : 0.0);
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public void resetPosition(Distance height) {
    leader.setPosition(height.in(Meters));
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/elevator/ElevatorIOSim.java`
```java
package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.ElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * Simulated elevator. Uses the real TalonFX IO (so the onboard Motion Magic loop runs) and feeds the
 * simulated motors from a WPILib ElevatorSim.
 */
public class ElevatorIOSim extends ElevatorIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);

  private final ElevatorSim physics =
      new ElevatorSim(
          SIM_MOTORS,
          GEAR_RATIO,
          CARRIAGE_MASS.in(Kilograms),
          DISTANCE_PER_ROTATION.in(Meters) / (2.0 * Math.PI),
          MIN_HEIGHT.in(Meters),
          MAX_HEIGHT.in(Meters),
          true,
          MIN_HEIGHT.in(Meters));
  private final TalonFXSimState leaderSim = leader.getSimState();
  private final TalonFXSimState followerSim = follower.getSimState();

  public ElevatorIOSim() {
    leaderSim.Orientation =
        LEADER_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    leaderSim.setSupplyVoltage(battery);
    followerSim.setSupplyVoltage(battery);

    physics.setInputVoltage(leaderSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    leaderSim.setRawRotorPosition(physics.getPosition() * ROTOR_ROTATIONS_PER_METER);
    leaderSim.setRotorVelocity(physics.getVelocity() * ROTOR_ROTATIONS_PER_METER);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/elevator/Elevator.java`
```java
package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.ElevatorConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2025 Reefscape-style elevator driven by its own state machine.
 *
 * <p>The elevator owns its goal. Commands and the superstructure only call {@link #setGoal}; the
 * periodic callback decides what the motors do and only sends a new request when it changes.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motors neutral.
 *   <li>{@code FAULT}: a motor is disconnected; motors neutral until it reconnects.
 *   <li>{@code HOMING}: drives down until it stalls on the hardstop, then zeroes. Runs on first
 *       enable, after a motor reboot, and on {@link #rehome()}.
 *   <li>{@code MOVING} / {@code AT_GOAL}: Motion Magic to the goal height.
 *   <li>{@code JAMMED}: stalled while moving, a move timed out, or homing timed out; motors neutral
 *       until a new goal is set or the elevator is rehomed.
 *   <li>{@code SYSID}: a SysId test is driving the motors.
 * </ul>
 */
public class Elevator implements Mechanism {
  /** Named heights. {@code TRACKING} follows the supplier from {@link #setTrackingSupplier}. */
  public enum Goal {
    STOW(Inches.of(0.0)),
    CORAL_STATION(Inches.of(3.0)),
    PROCESSOR(Inches.of(2.0)),
    L1(Inches.of(10.0)),
    L2(Inches.of(18.0)),
    L3(Inches.of(34.0)),
    L4(Inches.of(60.0)),
    LOWER_ALGAE(Inches.of(26.0)),
    UPPER_ALGAE(Inches.of(42.0)),
    BARGE(Inches.of(70.0)),
    TRACKING(null);

    private final Distance height;

    Goal(Distance height) {
      this.height = height;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    HOMING,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("elevator-disconnected", "Elevator motor disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "elevator-jammed",
          "Elevator jammed or failed to home. Set a new goal or rehome.",
          Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Distance> trackingSupplier = () -> MIN_HEIGHT;
  /** Where to hold after a SysId test; cleared by the next goal. */
  private Distance heldHeight = null;

  private boolean homed = false;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Elevator(ElevatorIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Elevator", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  /** Requests a goal. Also clears a jam so the elevator retries. */
  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldHeight != null) {
      goal = newGoal;
      heldHeight = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /** Height followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Distance> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  /** True once the elevator has settled at the current goal. */
  public boolean atGoal() {
    return atGoal;
  }

  public Distance getHeight() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  // ---------------------------------------------------------------- commands

  /** Sets the goal and finishes when the elevator reaches it. */
  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Elevator GoTo " + target);
  }

  /** Holds a goal while the command runs, then restores the previous goal. */
  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Elevator Hold " + target);
  }

  /** Re-runs current-based homing and finishes when homed. */
  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed);
        })
        .named("Elevator Rehome");
  }

  public Command sysIdQuasistatic(Direction direction) {
    return sysIdRoutine.quasistatic(direction);
  }

  public Command sysIdDynamic(Direction direction) {
    return sysIdRoutine.dynamic(direction);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("Elevator/State", state);
    Logger.recordOutput("Elevator/Goal", goal);
    Logger.recordOutputMeasure("Elevator/TargetHeight", targetHeight());
    Logger.recordOutput("Elevator/AtGoal", atGoal);
    Logger.recordOutput("Elevator/Homed", homed);
    Logger.recordOutput("Elevator/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (inputs.leaderReset) {
      homed = false;
    }
    boolean barelyMoving =
        inputs.velocity.abs(MetersPerSecond) < STALL_VELOCITY.in(MetersPerSecond);

    if (state == State.HOMING) {
      if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
        io.resetPosition(MIN_HEIGHT);
        homed = true;
        homingDetector.reset();
      } else if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
        jammed = true;
      }
    } else {
      homingDetector.reset();
    }

    if (state == State.MOVING) {
      boolean stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (stalled || timedOut) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState() {
    if (!inputs.leaderConnected || !inputs.followerConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    if (!homed) {
      return State.HOMING;
    }
    boolean inTolerance = inputs.position.isNear(targetHeight(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case HOMING -> io.setVoltage(HOMING_VOLTAGE, true);
      case MOVING, AT_GOAL -> io.setPosition(targetHeight());
      case SYSID -> {
        // The SysId command drives the motors.
      }
    }
  }

  private Distance targetHeight() {
    Distance target;
    if (heldHeight != null) {
      target = heldHeight;
    } else if (goal == Goal.TRACKING) {
      target = trackingSupplier.get();
    } else {
      target = goal.height;
    }
    return Meters.of(
        Math.clamp(target.in(Meters), MIN_HEIGHT.in(Meters), MAX_HEIGHT.in(Meters)));
  }

  // ---------------------------------------------------------------- SysId hooks

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage, false);
  }

  private void endSysId() {
    sysIdActive = false;
    heldHeight = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    if (!homed) {
      return true;
    }
    double meters = inputs.position.in(Meters);
    double margin = SYSID_LIMIT_MARGIN.in(Meters);
    return direction == Direction.FORWARD
        ? meters >= MAX_HEIGHT.in(Meters) - margin
        : meters <= MIN_HEIGHT.in(Meters) + margin;
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/subsystems/elevator
git commit -m "feat(elevator): add 2025 Reefscape elevator snippet with homing, jam detection, SysId"
```

---
### Task 4: Single-jointed arm (2024 Crescendo shooter pivot / amp arm)

**Files:**
- Create: `src/main/java/frc/robot/subsystems/arm/ArmConstants.java`, `ArmIO.java`, `ArmIOTalonFX.java`, `ArmIOSim.java`, `Arm.java`

**Interfaces:**
- Consumes: Task 2 lib; Task 1 `Constants`.
- Produces: `new Arm(ArmIO)`; `Arm.Goal {STOW, INTAKE, SUBWOOFER, PODIUM, AMP, TRAP, TRACKING}`; `Arm.State {DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID}`; `setGoal(Goal)`, `setTrackingSupplier(Supplier<Angle>)`, `getGoal()`, `getState()`, `atGoal()`, `Angle getAngle()`, `getSysIdRoutine()`, `goTo(Goal)`, `hold(Goal)`, `sysIdQuasistatic(Direction)`, `sysIdDynamic(Direction)`, `sysIdAll()`. IO: `ArmIOTalonFX`, `ArmIOSim`.

Angles are measured from horizontal (0 = arm level, positive = up), which is what Phoenix's `Arm_Cosine` gravity type expects.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/arm/ArmConstants.java`
```java
package frc.robot.subsystems.arm;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Single-jointed arm constants, sized for a 2024 Crescendo shooter pivot.
 *
 * <p>Angles are from horizontal (0 = level, positive = up). The CANcoder sits on the arm pivot
 * (1:1) and is fused into the Kraken, so the arm knows its angle at boot.
 *
 * <p>PLACEHOLDER VALUES: tune on the real robot.
 */
public final class ArmConstants {
  private ArmConstants() {}

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int MOTOR_ID = 15;
  public static final int CANCODER_ID = 16;
  public static final boolean MOTOR_INVERTED = false;
  public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
  /** Set so the CANcoder reads 0 with the arm level. */
  public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

  // Geometry
  /** Motor rotations per arm rotation. */
  public static final double GEAR_RATIO = 60.0;

  public static final Angle MIN_ANGLE = Degrees.of(-10.0);
  public static final Angle MAX_ANGLE = Degrees.of(115.0);

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(60.0);
  public static final Current SUPPLY_LIMIT = Amps.of(40.0);

  // Slot 0 gains (position unit: arm rotations)
  public static final double KS = 0.15; // volts
  public static final double KG = 0.40; // volts at horizontal
  public static final double KV = 7.0; // volts per (rot/s)
  public static final double KA = 0.10; // volts per (rot/s^2)
  public static final double KP = 60.0; // volts per rot
  public static final double KD = 2.0; // volts per (rot/s)

  // Motion Magic
  public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.0);
  public static final AngularAcceleration ACCELERATION = RotationsPerSecondPerSecond.of(3.0);

  // State machine
  public static final Angle TOLERANCE = Degrees.of(1.0);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
  public static final Angle SETPOINT_DEADBAND = Degrees.of(0.1);
  public static final Time MOVE_TIMEOUT = Seconds.of(2.0);
  public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final Current JAM_CURRENT = Amps.of(50.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
  public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10.0);

  // Simulation
  public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final Distance ARM_LENGTH = Inches.of(20.0);
  public static final MomentOfInertia ARM_MOI = KilogramSquareMeters.of(0.5);
  public static final Angle SIM_STARTING_ANGLE = MIN_ANGLE;
}
```

File: `src/main/java/frc/robot/subsystems/arm/ArmIO.java`
```java
package frc.robot.subsystems.arm;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Arm hardware abstraction. The default methods do nothing, which is the replay IO. */
public interface ArmIO {
  @AutoLog
  class ArmIOInputs {
    public boolean motorConnected = false;
    public boolean encoderConnected = false;

    /** Fused arm angle from the Talon. */
    public Angle position = Radians.zero();

    public AngularVelocity velocity = RadiansPerSecond.zero();
    /** Raw CANcoder absolute angle, for checking the offset. */
    public Angle absolutePosition = Radians.zero();

    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(ArmIOInputs inputs) {}

  /** Motion Magic to an angle. Only sent when the angle moves past the setpoint deadband. */
  default void setPosition(Angle angle) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/arm/ArmIOTalonFX.java`
```java
package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Arm on one Kraken with a CANcoder fused in (FusedCANcoder), Motion Magic with FOC. */
public class ArmIOTalonFX implements ArmIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
  protected final CANcoder encoder = new CANcoder(CANCODER_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Rotations)};

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();
  private final StatusSignal<Angle> absolutePosition = encoder.getAbsolutePosition();

  public ArmIOTalonFX() {
    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.MagnetOffset = CANCODER_OFFSET.in(Rotations);
    encoderConfig.MagnetSensor.SensorDirection =
        CANCODER_CLOCKWISE_POSITIVE
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, encoderConfig);

    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.FeedbackRemoteSensorID = CANCODER_ID;
    config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    config.Feedback.RotorToSensorRatio = GEAR_RATIO;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kG = KG;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ANGLE.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ANGLE.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature, absolutePosition);
    // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, encoder.getPosition(), encoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(motor, encoder);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position,
        velocity,
        appliedVoltage,
        statorCurrent,
        supplyCurrent,
        temperature,
        absolutePosition);
    inputs.motorConnected = motor.isConnected();
    inputs.encoderConnected = encoder.isConnected();
    inputs.position = position.getValue();
    inputs.velocity = velocity.getValue();
    inputs.absolutePosition = absolutePosition.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Angle angle) {
    double rotations = angle.in(Rotations);
    sender.sendIfMoved(positionRequest.withPosition(rotations), positionDeadbands, rotations);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/arm/ArmIOSim.java`
```java
package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/** Simulated arm: real TalonFX IO plus a WPILib SingleJointedArmSim. */
public class ArmIOSim extends ArmIOTalonFX {
  private final SingleJointedArmSim physics =
      new SingleJointedArmSim(
          SIM_MOTOR,
          GEAR_RATIO,
          ARM_MOI.in(KilogramSquareMeters),
          ARM_LENGTH.in(Meters),
          MIN_ANGLE.in(Radians),
          MAX_ANGLE.in(Radians),
          true,
          SIM_STARTING_ANGLE.in(Radians));
  private final TalonFXSimState motorSim = motor.getSimState();
  private final CANcoderSimState encoderSim = encoder.getSimState();

  public ArmIOSim() {
    motorSim.Orientation =
        MOTOR_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    encoderSim.Orientation =
        CANCODER_CLOCKWISE_POSITIVE
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderSim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double armRotations = Radians.of(physics.getAngle()).in(Rotations);
    double armRotationsPerSecond = RadiansPerSecond.of(physics.getVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(armRotations * GEAR_RATIO);
    motorSim.setRotorVelocity(armRotationsPerSecond * GEAR_RATIO);
    encoderSim.setRawPosition(armRotations - CANCODER_OFFSET.in(Rotations));
    encoderSim.setVelocity(armRotationsPerSecond);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/arm/Arm.java`
```java
package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2024 Crescendo-style single-jointed arm (shooter pivot / amp arm) driven by its own state
 * machine.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motor neutral.
 *   <li>{@code FAULT}: motor or CANcoder disconnected; motor neutral until both reconnect.
 *   <li>{@code MOVING} / {@code AT_GOAL}: Motion Magic to the goal angle.
 *   <li>{@code JAMMED}: stalled while moving or a move timed out; neutral until a new goal.
 *   <li>{@code SYSID}: a SysId test is driving the motor.
 * </ul>
 *
 * <p>No homing state: the fused CANcoder gives an absolute angle at boot.
 */
public class Arm implements Mechanism {
  /** Named angles from horizontal. {@code TRACKING} follows {@link #setTrackingSupplier}. */
  public enum Goal {
    STOW(Degrees.of(-10.0)),
    INTAKE(Degrees.of(-5.0)),
    SUBWOOFER(Degrees.of(55.0)),
    PODIUM(Degrees.of(32.0)),
    AMP(Degrees.of(100.0)),
    TRAP(Degrees.of(110.0)),
    TRACKING(null);

    private final Angle angle;

    Goal(Angle angle) {
      this.angle = angle;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("arm-disconnected", "Arm motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("arm-jammed", "Arm jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Angle> trackingSupplier = () -> Goal.STOW.angle;
  private Angle heldAngle = null;

  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Arm(ArmIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Arm", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  /** Requests a goal. Also clears a jam so the arm retries. */
  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldAngle != null) {
      goal = newGoal;
      heldAngle = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /** Angle followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Angle> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public Angle getAngle() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  // ---------------------------------------------------------------- commands

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Arm GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Arm Hold " + target);
  }

  public Command sysIdQuasistatic(Direction direction) {
    return sysIdRoutine.quasistatic(direction);
  }

  public Command sysIdDynamic(Direction direction) {
    return sysIdRoutine.dynamic(direction);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("Arm/State", state);
    Logger.recordOutput("Arm/Goal", goal);
    Logger.recordOutputMeasure("Arm/TargetAngle", targetAngle());
    Logger.recordOutput("Arm/AtGoal", atGoal);
    Logger.recordOutput("Arm/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean barelyMoving =
          inputs.velocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond);
      boolean stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (stalled || timedOut) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState() {
    if (!inputs.motorConnected || !inputs.encoderConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    boolean inTolerance = inputs.position.isNear(targetAngle(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> io.setPosition(targetAngle());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private Angle targetAngle() {
    Angle target;
    if (heldAngle != null) {
      target = heldAngle;
    } else if (goal == Goal.TRACKING) {
      target = trackingSupplier.get();
    } else {
      target = goal.angle;
    }
    return Radians.of(
        Math.clamp(target.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians)));
  }

  // ---------------------------------------------------------------- SysId hooks

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    heldAngle = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/subsystems/arm
git commit -m "feat(arm): add 2024 Crescendo single-jointed arm snippet with fused CANcoder"
```

---
### Task 5: Double-jointed arm (2023 Charged Up)

**Files:**
- Create: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmConstants.java`, `DoubleArmKinematics.java`, `DoubleArmDynamics.java`, `DoubleArmIO.java`, `DoubleArmIOTalonFX.java`, `DoubleArmIOSim.java`, `DoubleArm.java`

**Interfaces:**
- Consumes: Task 2 lib; Task 1 `Constants`.
- Produces:
  - `DoubleArmKinematics.JointAngles(Angle shoulder, Angle elbow)`; `new DoubleArmKinematics(Distance shoulderLength, Distance elbowLength, boolean elbowUp)`; `Translation2d forward(JointAngles)`; `Optional<JointAngles> inverse(Translation2d)`
  - `DoubleArmDynamics.JointVoltages(Voltage shoulder, Voltage elbow)`; `new DoubleArmDynamics()`; `JointVoltages gravityFeedforward(Angle shoulder, Angle elbow)`; `double[] simulate(double[] state, double shoulderVolts, double elbowVolts, double dtSeconds)` (state = shoulder rad, elbow rad, shoulder rad/s, elbow rad/s)
  - `new DoubleArm(DoubleArmIO)`; `DoubleArm.Goal {STOW, GROUND_CUBE, GROUND_CONE, SUBSTATION, MID_CUBE, MID_CONE, HIGH_CUBE, HIGH_CONE, TRACKING}`; `DoubleArm.State {DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID}`; `setGoal(Goal)`, `setTrackingSupplier(Supplier<Translation2d>)`, `getGoal()`, `getState()`, `atGoal()`, `JointAngles getAngles()`, `Translation2d getEndEffector()`, `getShoulderSysIdRoutine()`, `getElbowSysIdRoutine()`, `goTo(Goal)`, `hold(Goal)`, `sysIdAll()`.

Geometry: shoulder angle from horizontal; elbow angle relative to the first link (0 = straight out); end-effector point (x forward, z up) relative to the shoulder pivot. The elbow motor and CANcoder ride on the first link, so they measure the relative elbow angle. Gravity feedforward is computed from both joint angles and passed as Motion Magic `FeedForward`; slot kG is 0.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmConstants.java`
```java
package frc.robot.subsystems.doublearm;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Double-jointed arm constants, sized for a 2023 Charged Up scoring arm.
 *
 * <p>Shoulder angle is from horizontal. Elbow angle is relative to the first link (0 = straight).
 * Both joints have a CANcoder on the joint (1:1) fused into the Kraken.
 *
 * <p>PLACEHOLDER VALUES: measure masses/lengths from CAD and tune gains on the robot.
 */
public final class DoubleArmConstants {
  private DoubleArmConstants() {}

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int SHOULDER_ID = 20;
  public static final int SHOULDER_CANCODER_ID = 21;
  public static final int ELBOW_ID = 22;
  public static final int ELBOW_CANCODER_ID = 23;
  public static final boolean SHOULDER_INVERTED = false;
  public static final boolean ELBOW_INVERTED = false;
  public static final boolean SHOULDER_CANCODER_CLOCKWISE_POSITIVE = false;
  public static final boolean ELBOW_CANCODER_CLOCKWISE_POSITIVE = false;
  /** Set so the shoulder CANcoder reads 0 with the first link level. */
  public static final Angle SHOULDER_CANCODER_OFFSET = Rotations.of(0.0);
  /** Set so the elbow CANcoder reads 0 with the second link in line with the first. */
  public static final Angle ELBOW_CANCODER_OFFSET = Rotations.of(0.0);

  // Gearing (motor rotations per joint rotation)
  public static final double SHOULDER_GEAR_RATIO = 100.0;
  public static final double ELBOW_GEAR_RATIO = 60.0;

  // Range of motion
  public static final Angle SHOULDER_MIN = Degrees.of(-90.0);
  public static final Angle SHOULDER_MAX = Degrees.of(90.0);
  public static final Angle ELBOW_MIN = Degrees.of(-170.0);
  public static final Angle ELBOW_MAX = Degrees.of(170.0);

  // Link properties
  public static final Distance SHOULDER_LENGTH = Inches.of(30.0);
  public static final Distance ELBOW_LENGTH = Inches.of(25.0);
  /** Distance from each joint to its link's center of mass. */
  public static final Distance SHOULDER_COM = Inches.of(15.0);

  public static final Distance ELBOW_COM = Inches.of(14.0);
  public static final Mass SHOULDER_MASS = Pounds.of(8.0);
  /** Second link plus end effector. */
  public static final Mass ELBOW_MASS = Pounds.of(7.0);
  /** Moments of inertia about each link's center of mass. */
  public static final MomentOfInertia SHOULDER_MOI = KilogramSquareMeters.of(0.25);

  public static final MomentOfInertia ELBOW_MOI = KilogramSquareMeters.of(0.15);
  public static final DCMotor SHOULDER_MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final DCMotor ELBOW_MOTOR = DCMotor.getKrakenX60Foc(1);

  /** Which inverse-kinematics solution Cartesian goals use. Flip if the elbow bends the wrong way. */
  public static final boolean ELBOW_UP = true;

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(60.0);
  public static final Current SUPPLY_LIMIT = Amps.of(40.0);

  // Slot 0 gains (position unit: joint rotations). No kG; gravity comes from DoubleArmDynamics.
  public static final double SHOULDER_KS = 0.15;
  public static final double SHOULDER_KV = 11.0;
  public static final double SHOULDER_KA = 0.2;
  public static final double SHOULDER_KP = 80.0;
  public static final double SHOULDER_KD = 3.0;
  public static final double ELBOW_KS = 0.12;
  public static final double ELBOW_KV = 7.0;
  public static final double ELBOW_KA = 0.1;
  public static final double ELBOW_KP = 60.0;
  public static final double ELBOW_KD = 2.0;

  // Motion Magic
  public static final AngularVelocity SHOULDER_CRUISE_VELOCITY = RotationsPerSecond.of(0.6);
  public static final AngularAcceleration SHOULDER_ACCELERATION = RotationsPerSecondPerSecond.of(2.0);
  public static final AngularVelocity ELBOW_CRUISE_VELOCITY = RotationsPerSecond.of(1.0);
  public static final AngularAcceleration ELBOW_ACCELERATION = RotationsPerSecondPerSecond.of(3.0);

  // State machine
  public static final Angle TOLERANCE = Degrees.of(1.5);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
  public static final Angle SETPOINT_DEADBAND = Degrees.of(0.1);
  /** Gravity feedforward is only re-sent once it changes by this much. */
  public static final Voltage FEEDFORWARD_DEADBAND = Volts.of(0.05);

  public static final Time MOVE_TIMEOUT = Seconds.of(3.0);
  public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final Current JAM_CURRENT = Amps.of(50.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId (one joint at a time; the other holds position)
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
  public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10.0);

  // Simulation
  public static final Angle SIM_STARTING_SHOULDER = Degrees.of(-80.0);
  public static final Angle SIM_STARTING_ELBOW = Degrees.of(150.0);
}
```

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmKinematics.java`
```java
package frc.robot.subsystems.doublearm;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * Two-link planar kinematics. Shoulder angle is from horizontal; elbow angle is relative to the
 * first link. Points are (x forward, z up) from the shoulder pivot, stored in a Translation2d as
 * (x, y = z).
 */
public final class DoubleArmKinematics {
  /** Joint angles: shoulder from horizontal, elbow relative to the first link. */
  public record JointAngles(Angle shoulder, Angle elbow) {}

  private final double shoulderLength;
  private final double elbowLength;
  private final boolean elbowUp;

  public DoubleArmKinematics(Distance shoulderLength, Distance elbowLength, boolean elbowUp) {
    this.shoulderLength = shoulderLength.in(Meters);
    this.elbowLength = elbowLength.in(Meters);
    this.elbowUp = elbowUp;
  }

  /** End-effector position for the given joint angles. */
  public Translation2d forward(JointAngles joints) {
    double shoulder = joints.shoulder().in(Radians);
    double absoluteElbow = shoulder + joints.elbow().in(Radians);
    return new Translation2d(
        shoulderLength * Math.cos(shoulder) + elbowLength * Math.cos(absoluteElbow),
        shoulderLength * Math.sin(shoulder) + elbowLength * Math.sin(absoluteElbow));
  }

  /** Joint angles that reach a point, or empty if the point is out of reach. */
  public Optional<JointAngles> inverse(Translation2d point) {
    double x = point.getX();
    double z = point.getY();
    double cosElbow =
        (x * x + z * z - shoulderLength * shoulderLength - elbowLength * elbowLength)
            / (2.0 * shoulderLength * elbowLength);
    if (cosElbow < -1.0 || cosElbow > 1.0) {
      return Optional.empty();
    }
    // A negative relative elbow angle puts the elbow above the shoulder-to-target line.
    double elbow = (elbowUp ? -1.0 : 1.0) * Math.acos(cosElbow);
    double shoulder =
        Math.atan2(z, x)
            - Math.atan2(elbowLength * Math.sin(elbow), shoulderLength + elbowLength * Math.cos(elbow));
    return Optional.of(new JointAngles(Radians.of(shoulder), Radians.of(elbow)));
  }
}
```

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmDynamics.java`
```java
package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

/**
 * Two-link arm dynamics: M(q) q'' + h(q, q') + g(q) = tau.
 *
 * <p>Used for the gravity feedforward on the real robot and for the physics model in simulation.
 * q = (shoulder from horizontal, elbow relative to the first link).
 */
public final class DoubleArmDynamics {
  /** Feedforward voltages for both joints. */
  public record JointVoltages(Voltage shoulder, Voltage elbow) {}

  private static final double GRAVITY = 9.80665;
  private static final int SIM_SUBSTEPS = 10;

  private final double m1 = SHOULDER_MASS.in(Kilograms);
  private final double m2 = ELBOW_MASS.in(Kilograms);
  private final double l1 = SHOULDER_LENGTH.in(Meters);
  private final double r1 = SHOULDER_COM.in(Meters);
  private final double r2 = ELBOW_COM.in(Meters);
  private final double i1 = SHOULDER_MOI.in(KilogramSquareMeters);
  private final double i2 = ELBOW_MOI.in(KilogramSquareMeters);

  /** Voltages that hold the arm still against gravity at the given joint angles. */
  public JointVoltages gravityFeedforward(Angle shoulder, Angle elbow) {
    double[] torque = gravityTorque(shoulder.in(Radians), elbow.in(Radians));
    return new JointVoltages(
        Volts.of(SHOULDER_MOTOR.getVoltage(torque[0] / SHOULDER_GEAR_RATIO, 0.0)),
        Volts.of(ELBOW_MOTOR.getVoltage(torque[1] / ELBOW_GEAR_RATIO, 0.0)));
  }

  /**
   * Advances the arm by dt with RK4, clamping at the joint limits.
   *
   * @param state {shoulder rad, elbow rad, shoulder rad/s, elbow rad/s}
   * @return the new state
   */
  public double[] simulate(double[] state, double shoulderVolts, double elbowVolts, double dtSeconds) {
    double h = dtSeconds / SIM_SUBSTEPS;
    double[] x = state.clone();
    for (int i = 0; i < SIM_SUBSTEPS; i++) {
      double[] k1 = derivative(x, shoulderVolts, elbowVolts);
      double[] k2 = derivative(add(x, k1, h / 2.0), shoulderVolts, elbowVolts);
      double[] k3 = derivative(add(x, k2, h / 2.0), shoulderVolts, elbowVolts);
      double[] k4 = derivative(add(x, k3, h), shoulderVolts, elbowVolts);
      for (int j = 0; j < 4; j++) {
        x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
      }
      clamp(x, 0, 2, SHOULDER_MIN.in(Radians), SHOULDER_MAX.in(Radians));
      clamp(x, 1, 3, ELBOW_MIN.in(Radians), ELBOW_MAX.in(Radians));
    }
    return x;
  }

  private double[] gravityTorque(double shoulder, double elbow) {
    double elbowTerm = m2 * r2 * GRAVITY * Math.cos(shoulder + elbow);
    return new double[] {(m1 * r1 + m2 * l1) * GRAVITY * Math.cos(shoulder) + elbowTerm, elbowTerm};
  }

  private double[] derivative(double[] x, double shoulderVolts, double elbowVolts) {
    double elbow = x[1];
    double w1 = x[2];
    double w2 = x[3];
    double c2 = Math.cos(elbow);
    double s2 = Math.sin(elbow);

    double m11 = m1 * r1 * r1 + i1 + m2 * (l1 * l1 + r2 * r2 + 2.0 * l1 * r2 * c2) + i2;
    double m12 = m2 * (r2 * r2 + l1 * r2 * c2) + i2;
    double m22 = m2 * r2 * r2 + i2;

    double h1 = -m2 * l1 * r2 * s2 * (2.0 * w1 * w2 + w2 * w2);
    double h2 = m2 * l1 * r2 * s2 * w1 * w1;
    double[] g = gravityTorque(x[0], elbow);

    double tau1 =
        SHOULDER_GEAR_RATIO
            * SHOULDER_MOTOR.getTorque(SHOULDER_MOTOR.getCurrent(w1 * SHOULDER_GEAR_RATIO, shoulderVolts));
    double tau2 =
        ELBOW_GEAR_RATIO * ELBOW_MOTOR.getTorque(ELBOW_MOTOR.getCurrent(w2 * ELBOW_GEAR_RATIO, elbowVolts));

    double b1 = tau1 - h1 - g[0];
    double b2 = tau2 - h2 - g[1];
    double det = m11 * m22 - m12 * m12;
    double a1 = (m22 * b1 - m12 * b2) / det;
    double a2 = (m11 * b2 - m12 * b1) / det;
    return new double[] {w1, w2, a1, a2};
  }

  private static double[] add(double[] x, double[] dx, double scale) {
    double[] out = new double[x.length];
    for (int i = 0; i < x.length; i++) {
      out[i] = x[i] + dx[i] * scale;
    }
    return out;
  }

  private static void clamp(double[] x, int position, int velocity, double min, double max) {
    if (x[position] < min) {
      x[position] = min;
      x[velocity] = Math.max(0.0, x[velocity]);
    } else if (x[position] > max) {
      x[position] = max;
      x[velocity] = Math.min(0.0, x[velocity]);
    }
  }
}
```

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmIO.java`
```java
package frc.robot.subsystems.doublearm;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Double-jointed arm hardware abstraction. The default methods do nothing (replay IO). */
public interface DoubleArmIO {
  @AutoLog
  class DoubleArmIOInputs {
    public boolean shoulderConnected = false;
    public boolean shoulderEncoderConnected = false;
    public boolean elbowConnected = false;
    public boolean elbowEncoderConnected = false;

    public Angle shoulderPosition = Radians.zero();
    public AngularVelocity shoulderVelocity = RadiansPerSecond.zero();
    public Voltage shoulderAppliedVoltage = Volts.zero();
    public Current shoulderStatorCurrent = Amps.zero();
    public Current shoulderSupplyCurrent = Amps.zero();
    public Temperature shoulderTemperature = Celsius.zero();

    public Angle elbowPosition = Radians.zero();
    public AngularVelocity elbowVelocity = RadiansPerSecond.zero();
    public Voltage elbowAppliedVoltage = Volts.zero();
    public Current elbowStatorCurrent = Amps.zero();
    public Current elbowSupplyCurrent = Amps.zero();
    public Temperature elbowTemperature = Celsius.zero();
  }

  default void updateInputs(DoubleArmIOInputs inputs) {}

  /** Motion Magic to a shoulder angle with a gravity feedforward. */
  default void setShoulderPosition(Angle angle, Voltage feedforward) {}

  /** Motion Magic to an elbow angle with a gravity feedforward. */
  default void setElbowPosition(Angle angle, Voltage feedforward) {}

  default void setShoulderVoltage(Voltage voltage) {}

  default void setElbowVoltage(Voltage voltage) {}

  /** Both joints neutral. */
  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmIOTalonFX.java`
```java
package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Shoulder and elbow Krakens, each with a fused CANcoder, Motion Magic with FOC. */
public class DoubleArmIOTalonFX implements DoubleArmIO {
  protected final TalonFX shoulder = new TalonFX(SHOULDER_ID, BUS);
  protected final CANcoder shoulderEncoder = new CANcoder(SHOULDER_CANCODER_ID, BUS);
  protected final TalonFX elbow = new TalonFX(ELBOW_ID, BUS);
  protected final CANcoder elbowEncoder = new CANcoder(ELBOW_CANCODER_ID, BUS);

  private final MotionMagicVoltage shoulderRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final MotionMagicVoltage elbowRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut shoulderVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut elbowVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender shoulderSender = new ControlSender(shoulder);
  private final ControlSender elbowSender = new ControlSender(elbow);
  private final double[] positionDeadbands = {
    SETPOINT_DEADBAND.in(Rotations), FEEDFORWARD_DEADBAND.in(Volts)
  };

  private final StatusSignal<Angle> shoulderPosition = shoulder.getPosition();
  private final StatusSignal<AngularVelocity> shoulderVelocity = shoulder.getVelocity();
  private final StatusSignal<Voltage> shoulderVoltage = shoulder.getMotorVoltage();
  private final StatusSignal<Current> shoulderStator = shoulder.getStatorCurrent();
  private final StatusSignal<Current> shoulderSupply = shoulder.getSupplyCurrent();
  private final StatusSignal<Temperature> shoulderTemp = shoulder.getDeviceTemp();
  private final StatusSignal<Angle> elbowPosition = elbow.getPosition();
  private final StatusSignal<AngularVelocity> elbowVelocity = elbow.getVelocity();
  private final StatusSignal<Voltage> elbowVoltage = elbow.getMotorVoltage();
  private final StatusSignal<Current> elbowStator = elbow.getStatorCurrent();
  private final StatusSignal<Current> elbowSupply = elbow.getSupplyCurrent();
  private final StatusSignal<Temperature> elbowTemp = elbow.getDeviceTemp();

  public DoubleArmIOTalonFX() {
    configureEncoder(shoulderEncoder, SHOULDER_CANCODER_OFFSET, SHOULDER_CANCODER_CLOCKWISE_POSITIVE);
    configureEncoder(elbowEncoder, ELBOW_CANCODER_OFFSET, ELBOW_CANCODER_CLOCKWISE_POSITIVE);
    configureMotor(
        shoulder,
        SHOULDER_INVERTED,
        SHOULDER_CANCODER_ID,
        SHOULDER_GEAR_RATIO,
        new Slot0Configs()
            .withKS(SHOULDER_KS)
            .withKV(SHOULDER_KV)
            .withKA(SHOULDER_KA)
            .withKP(SHOULDER_KP)
            .withKD(SHOULDER_KD),
        SHOULDER_CRUISE_VELOCITY,
        SHOULDER_ACCELERATION,
        SHOULDER_MIN,
        SHOULDER_MAX);
    configureMotor(
        elbow,
        ELBOW_INVERTED,
        ELBOW_CANCODER_ID,
        ELBOW_GEAR_RATIO,
        new Slot0Configs()
            .withKS(ELBOW_KS)
            .withKV(ELBOW_KV)
            .withKA(ELBOW_KA)
            .withKP(ELBOW_KP)
            .withKD(ELBOW_KD),
        ELBOW_CRUISE_VELOCITY,
        ELBOW_ACCELERATION,
        ELBOW_MIN,
        ELBOW_MAX);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        shoulderPosition,
        shoulderVelocity,
        shoulderVoltage,
        shoulderStator,
        shoulderSupply,
        elbowPosition,
        elbowVelocity,
        elbowVoltage,
        elbowStator,
        elbowSupply);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, shoulderTemp, elbowTemp);
    // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        shoulderEncoder.getPosition(),
        shoulderEncoder.getVelocity(),
        elbowEncoder.getPosition(),
        elbowEncoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(shoulder, shoulderEncoder, elbow, elbowEncoder);
  }

  private static void configureEncoder(CANcoder encoder, Angle offset, boolean clockwisePositive) {
    var config = new CANcoderConfiguration();
    config.MagnetSensor.MagnetOffset = offset.in(Rotations);
    config.MagnetSensor.SensorDirection =
        clockwisePositive
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, config);
  }

  private static void configureMotor(
      TalonFX motor,
      boolean inverted,
      int encoderId,
      double gearRatio,
      Slot0Configs gains,
      AngularVelocity cruiseVelocity,
      AngularAcceleration acceleration,
      Angle min,
      Angle max) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.FeedbackRemoteSensorID = encoderId;
    config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    config.Feedback.RotorToSensorRatio = gearRatio;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0 = gains;
    config.MotionMagic.MotionMagicCruiseVelocity = cruiseVelocity.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = acceleration.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = max.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = min.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);
  }

  @Override
  public void updateInputs(DoubleArmIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        shoulderPosition,
        shoulderVelocity,
        shoulderVoltage,
        shoulderStator,
        shoulderSupply,
        shoulderTemp,
        elbowPosition,
        elbowVelocity,
        elbowVoltage,
        elbowStator,
        elbowSupply,
        elbowTemp);
    inputs.shoulderConnected = shoulder.isConnected();
    inputs.shoulderEncoderConnected = shoulderEncoder.isConnected();
    inputs.elbowConnected = elbow.isConnected();
    inputs.elbowEncoderConnected = elbowEncoder.isConnected();

    inputs.shoulderPosition = shoulderPosition.getValue();
    inputs.shoulderVelocity = shoulderVelocity.getValue();
    inputs.shoulderAppliedVoltage = shoulderVoltage.getValue();
    inputs.shoulderStatorCurrent = shoulderStator.getValue();
    inputs.shoulderSupplyCurrent = shoulderSupply.getValue();
    inputs.shoulderTemperature = shoulderTemp.getValue();

    inputs.elbowPosition = elbowPosition.getValue();
    inputs.elbowVelocity = elbowVelocity.getValue();
    inputs.elbowAppliedVoltage = elbowVoltage.getValue();
    inputs.elbowStatorCurrent = elbowStator.getValue();
    inputs.elbowSupplyCurrent = elbowSupply.getValue();
    inputs.elbowTemperature = elbowTemp.getValue();
  }

  @Override
  public void setShoulderPosition(Angle angle, Voltage feedforward) {
    double rotations = angle.in(Rotations);
    double volts = feedforward.in(Volts);
    shoulderSender.sendIfMoved(
        shoulderRequest.withPosition(rotations).withFeedForward(volts),
        positionDeadbands,
        rotations,
        volts);
  }

  @Override
  public void setElbowPosition(Angle angle, Voltage feedforward) {
    double rotations = angle.in(Rotations);
    double volts = feedforward.in(Volts);
    elbowSender.sendIfMoved(
        elbowRequest.withPosition(rotations).withFeedForward(volts),
        positionDeadbands,
        rotations,
        volts);
  }

  @Override
  public void setShoulderVoltage(Voltage voltage) {
    shoulderSender.send(shoulderVoltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void setElbowVoltage(Voltage voltage) {
    elbowSender.send(elbowVoltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    shoulderSender.send(neutralRequest);
    elbowSender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return shoulderSender.getSendCount() + elbowSender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArmIOSim.java`
```java
package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.system.RobotController;

/** Simulated double-jointed arm: real TalonFX IO plus {@link DoubleArmDynamics}. */
public class DoubleArmIOSim extends DoubleArmIOTalonFX {
  private final DoubleArmDynamics dynamics = new DoubleArmDynamics();
  private double[] state = {
    SIM_STARTING_SHOULDER.in(Radians), SIM_STARTING_ELBOW.in(Radians), 0.0, 0.0
  };

  private final TalonFXSimState shoulderSim = shoulder.getSimState();
  private final TalonFXSimState elbowSim = elbow.getSimState();
  private final CANcoderSimState shoulderEncoderSim = shoulderEncoder.getSimState();
  private final CANcoderSimState elbowEncoderSim = elbowEncoder.getSimState();

  public DoubleArmIOSim() {
    shoulderSim.Orientation = orientation(SHOULDER_INVERTED);
    elbowSim.Orientation = orientation(ELBOW_INVERTED);
    shoulderEncoderSim.Orientation = orientation(SHOULDER_CANCODER_CLOCKWISE_POSITIVE);
    elbowEncoderSim.Orientation = orientation(ELBOW_CANCODER_CLOCKWISE_POSITIVE);
    shoulderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    elbowSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  private static ChassisReference orientation(boolean clockwisePositive) {
    return clockwisePositive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(DoubleArmIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    shoulderSim.setSupplyVoltage(battery);
    elbowSim.setSupplyVoltage(battery);
    shoulderEncoderSim.setSupplyVoltage(battery);
    elbowEncoderSim.setSupplyVoltage(battery);

    state =
        dynamics.simulate(
            state,
            shoulderSim.getMotorVoltage(),
            elbowSim.getMotorVoltage(),
            Constants.LOOP_PERIOD.in(Seconds));

    double shoulderRotations = Radians.of(state[0]).in(Rotations);
    double elbowRotations = Radians.of(state[1]).in(Rotations);
    double shoulderRps = RadiansPerSecond.of(state[2]).in(RotationsPerSecond);
    double elbowRps = RadiansPerSecond.of(state[3]).in(RotationsPerSecond);

    shoulderSim.setRawRotorPosition(shoulderRotations * SHOULDER_GEAR_RATIO);
    shoulderSim.setRotorVelocity(shoulderRps * SHOULDER_GEAR_RATIO);
    elbowSim.setRawRotorPosition(elbowRotations * ELBOW_GEAR_RATIO);
    elbowSim.setRotorVelocity(elbowRps * ELBOW_GEAR_RATIO);
    shoulderEncoderSim.setRawPosition(shoulderRotations - SHOULDER_CANCODER_OFFSET.in(Rotations));
    shoulderEncoderSim.setVelocity(shoulderRps);
    elbowEncoderSim.setRawPosition(elbowRotations - ELBOW_CANCODER_OFFSET.in(Rotations));
    elbowEncoderSim.setVelocity(elbowRps);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/doublearm/DoubleArm.java`
```java
package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import frc.robot.subsystems.doublearm.DoubleArmDynamics.JointVoltages;
import frc.robot.subsystems.doublearm.DoubleArmKinematics.JointAngles;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2023 Charged Up-style double-jointed arm driven by its own state machine.
 *
 * <p>Goals are joint angles or end-effector points (x forward, z up from the shoulder pivot)
 * solved with inverse kinematics. Gravity feedforward for both joints comes from {@link
 * DoubleArmDynamics} using the measured angles and is re-sent only when it moves past its
 * deadband.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motors neutral.
 *   <li>{@code FAULT}: a motor or CANcoder is disconnected; motors neutral.
 *   <li>{@code MOVING} / {@code AT_GOAL}: both joints Motion Magic to the target; AT_GOAL needs
 *       both inside tolerance.
 *   <li>{@code JAMMED}: a joint stalled or a move timed out; neutral until a new goal.
 *   <li>{@code SYSID}: one joint runs a SysId test while the other holds position.
 * </ul>
 */
public class DoubleArm implements Mechanism {
  /** Named poses. Points are (x forward, z up) from the shoulder pivot. */
  public enum Goal {
    STOW(new JointAngles(Degrees.of(-80.0), Degrees.of(150.0))),
    GROUND_CUBE(new Translation2d(Inches.of(32.0), Inches.of(-20.0))),
    GROUND_CONE(new Translation2d(Inches.of(34.0), Inches.of(-18.0))),
    SUBSTATION(new Translation2d(Inches.of(28.0), Inches.of(20.0))),
    MID_CUBE(new Translation2d(Inches.of(40.0), Inches.of(5.0))),
    MID_CONE(new Translation2d(Inches.of(42.0), Inches.of(12.0))),
    HIGH_CUBE(new Translation2d(Inches.of(48.0), Inches.of(14.0))),
    HIGH_CONE(new Translation2d(Inches.of(48.0), Inches.of(24.0))),
    /** Follows the point from {@link #setTrackingSupplier}. */
    TRACKING();

    private final JointAngles joints;
    private final Translation2d point;

    Goal(JointAngles joints) {
      this.joints = joints;
      this.point = null;
    }

    Goal(Translation2d point) {
      this.joints = null;
      this.point = point;
    }

    Goal() {
      this.joints = null;
      this.point = null;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private enum Joint {
    SHOULDER,
    ELBOW
  }

  private final DoubleArmIO io;
  private final DoubleArmIOInputsAutoLogged inputs = new DoubleArmIOInputsAutoLogged();
  private final DoubleArmKinematics kinematics =
      new DoubleArmKinematics(SHOULDER_LENGTH, ELBOW_LENGTH, ELBOW_UP);
  private final DoubleArmDynamics dynamics = new DoubleArmDynamics();
  private final SysIdRoutine shoulderSysId;
  private final SysIdRoutine elbowSysId;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector shoulderJamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final StallDetector elbowJamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("doublearm-disconnected", "Double arm motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("doublearm-jammed", "Double arm jammed. Set a new goal to retry.", Alert.Level.HIGH);
  private final Alert unreachableAlert =
      new Alert("doublearm-unreachable", "Double arm goal is out of reach; holding last target.", Alert.Level.MEDIUM);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Translation2d> trackingSupplier = () -> new Translation2d(Inches.of(30.0), Inches.of(0.0));
  private JointAngles lastTarget = Goal.STOW.joints;
  private JointAngles heldTarget = null;
  private boolean unreachable = false;

  private boolean jammed = false;
  private boolean atGoal = false;
  private Joint sysIdJoint = null;
  private JointAngles sysIdHold = null;

  public DoubleArm(DoubleArmIO io) {
    this.io = io;
    shoulderSysId =
        new SysIdRoutine(
            "DoubleArm/Shoulder",
            this,
            voltage -> runSysIdVoltage(Joint.SHOULDER, voltage),
            this::endSysId,
            direction -> atSysIdLimit(Joint.SHOULDER, direction),
            SYSID_CONFIG);
    elbowSysId =
        new SysIdRoutine(
            "DoubleArm/Elbow",
            this,
            voltage -> runSysIdVoltage(Joint.ELBOW, voltage),
            this::endSysId,
            direction -> atSysIdLimit(Joint.ELBOW, direction),
            SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldTarget != null) {
      goal = newGoal;
      heldTarget = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /** End-effector point followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Translation2d> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public JointAngles getAngles() {
    return new JointAngles(inputs.shoulderPosition, inputs.elbowPosition);
  }

  public Translation2d getEndEffector() {
    return kinematics.forward(getAngles());
  }

  public SysIdRoutine getShoulderSysIdRoutine() {
    return shoulderSysId;
  }

  public SysIdRoutine getElbowSysIdRoutine() {
    return elbowSysId;
  }

  // ---------------------------------------------------------------- commands

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("DoubleArm GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("DoubleArm Hold " + target);
  }

  /** Full SysId for the shoulder, then the elbow. */
  public Command sysIdAll() {
    return Command.sequence(shoulderSysId.all(), elbowSysId.all()).named("DoubleArm SysId All");
  }

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("DoubleArm", inputs);

    JointAngles target = target();
    updateDetectors();
    State next = nextState(target);
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput(target);

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    unreachableAlert.set(unreachable);
    Logger.recordOutput("DoubleArm/State", state);
    Logger.recordOutput("DoubleArm/Goal", goal);
    Logger.recordOutputMeasure("DoubleArm/TargetShoulder", target.shoulder());
    Logger.recordOutputMeasure("DoubleArm/TargetElbow", target.elbow());
    Logger.recordOutput("DoubleArm/EndEffector", getEndEffector());
    Logger.recordOutput("DoubleArm/AtGoal", atGoal);
    Logger.recordOutput("DoubleArm/Unreachable", unreachable);
    Logger.recordOutput("DoubleArm/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean shoulderStalled =
          shoulderJamDetector.update(
              inputs.shoulderStatorCurrent,
              inputs.shoulderVelocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond));
      boolean elbowStalled =
          elbowJamDetector.update(
              inputs.elbowStatorCurrent,
              inputs.elbowVelocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond));
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (shoulderStalled || elbowStalled || timedOut) {
        jammed = true;
      }
    } else {
      shoulderJamDetector.reset();
      elbowJamDetector.reset();
    }
  }

  private State nextState(JointAngles target) {
    if (!inputs.shoulderConnected
        || !inputs.shoulderEncoderConnected
        || !inputs.elbowConnected
        || !inputs.elbowEncoderConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdJoint != null) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    boolean inTolerance =
        inputs.shoulderPosition.isNear(target.shoulder(), TOLERANCE)
            && inputs.elbowPosition.isNear(target.elbow(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput(JointAngles target) {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> {
        JointVoltages ff = gravityFeedforward();
        io.setShoulderPosition(target.shoulder(), ff.shoulder());
        io.setElbowPosition(target.elbow(), ff.elbow());
      }
      case SYSID -> {
        // The SysId command drives the joint under test; hold the other one.
        JointVoltages ff = gravityFeedforward();
        if (sysIdJoint == Joint.SHOULDER) {
          io.setElbowPosition(sysIdHold.elbow(), ff.elbow());
        } else {
          io.setShoulderPosition(sysIdHold.shoulder(), ff.shoulder());
        }
      }
    }
  }

  private JointVoltages gravityFeedforward() {
    return dynamics.gravityFeedforward(inputs.shoulderPosition, inputs.elbowPosition);
  }

  /** Resolves the goal to clamped joint angles, keeping the last target if a point is unreachable. */
  private JointAngles target() {
    Optional<JointAngles> resolved;
    if (heldTarget != null) {
      resolved = Optional.of(heldTarget);
    } else if (goal.joints != null) {
      resolved = Optional.of(goal.joints);
    } else if (goal.point != null) {
      resolved = kinematics.inverse(goal.point);
    } else {
      resolved = kinematics.inverse(trackingSupplier.get());
    }
    unreachable = resolved.isEmpty();
    resolved.ifPresent(joints -> lastTarget = clamp(joints));
    return lastTarget;
  }

  private static JointAngles clamp(JointAngles joints) {
    return new JointAngles(
        clamp(joints.shoulder(), SHOULDER_MIN, SHOULDER_MAX), clamp(joints.elbow(), ELBOW_MIN, ELBOW_MAX));
  }

  private static Angle clamp(Angle angle, Angle min, Angle max) {
    return Radians.of(Math.clamp(angle.in(Radians), min.in(Radians), max.in(Radians)));
  }

  // ---------------------------------------------------------------- SysId hooks

  private void runSysIdVoltage(Joint joint, Voltage voltage) {
    if (sysIdJoint == null) {
      sysIdJoint = joint;
      sysIdHold = getAngles();
    }
    if (joint == Joint.SHOULDER) {
      io.setShoulderVoltage(voltage);
    } else {
      io.setElbowVoltage(voltage);
    }
  }

  private void endSysId() {
    sysIdJoint = null;
    heldTarget = getAngles();
  }

  private boolean atSysIdLimit(Joint joint, Direction direction) {
    Angle position = joint == Joint.SHOULDER ? inputs.shoulderPosition : inputs.elbowPosition;
    Angle min = joint == Joint.SHOULDER ? SHOULDER_MIN : ELBOW_MIN;
    Angle max = joint == Joint.SHOULDER ? SHOULDER_MAX : ELBOW_MAX;
    double radians = position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= max.in(Radians) - margin
        : radians <= min.in(Radians) + margin;
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/subsystems/doublearm
git commit -m "feat(doublearm): add 2023 Charged Up double-jointed arm with IK, coupled gravity FF, 2-link sim"
```

---
### Task 6: Rotating intake (2024 Crescendo ground intake) — pivot + rollers

**Files:**
- Create in `src/main/java/frc/robot/subsystems/rotatingintake/`: `RotatingIntakeConstants.java`, `IntakePivotIO.java`, `IntakePivotIOTalonFX.java`, `IntakePivotIOSim.java`, `IntakePivot.java`, `IntakeRollersIO.java`, `IntakeRollersIOTalonFX.java`, `IntakeRollersIOSim.java`, `IntakeRollers.java`

**Interfaces:**
- Consumes: Task 2 lib; Task 1 `Constants`.
- Produces:
  - `RotatingIntakeConstants.PivotType {SLAPDOWN, FOUR_BAR}` with `kG`, `simMoi`, `simLength`; `RotatingIntakeConstants.Pivot.*`, `RotatingIntakeConstants.Rollers.*`
  - `new IntakePivot(IntakePivotIO)`; `IntakePivot.Goal {STOW, DEPLOYED, HANDOFF}`; `IntakePivot.State {DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID}`; `setGoal`, `getGoal`, `getState`, `atGoal`, `Angle getAngle()`, `getSysIdRoutine`, `goTo`, `hold`, `sysIdAll`
  - `new IntakeRollers(IntakeRollersIO)` (this package's own copy); `IntakeRollers.Goal {IDLE, INTAKE, EJECT, HOLD}`; `IntakeRollers.State {DISABLED, FAULT, IDLE, INTAKING, HAS_PIECE, EJECTING, SYSID}`; `setGoal`, `getGoal`, `getState`, `boolean hasGamePiece()`, `getSysIdRoutine`, `hold(Goal)`, `intakeUntilPiece()`, `sysIdAll`

Rollers behaviour: `INTAKE` runs the intake voltage until a stall (high current, low speed, after a spin-up grace period) marks a piece, then drops to the hold voltage. `IDLE` keeps the hold voltage while a piece is held, otherwise neutral. `EJECT` runs the eject voltage and clears the piece after the eject time. `HOLD` marks a piece (e.g. preload) and holds it.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/rotatingintake/RotatingIntakeConstants.java`
```java
package frc.robot.subsystems.rotatingintake;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Rotating intake constants, sized for a 2024 Crescendo under-bumper ground intake.
 *
 * <p>Pivot angles are from horizontal (0 = level, positive = up toward stowed). The pivot CANcoder
 * is fused into the Kraken. PLACEHOLDER VALUES: tune on the real robot.
 */
public final class RotatingIntakeConstants {
  private RotatingIntakeConstants() {}

  /**
   * Intake geometry. Both use the Talon's Arm_Cosine gravity term; they differ in how much gravity
   * load and inertia the pivot sees.
   */
  public enum PivotType {
    /** Single pivot; the whole intake swings like an arm. */
    SLAPDOWN(0.35, KilogramSquareMeters.of(0.12), Inches.of(14.0)),
    /**
     * Parallel four-bar; the crank angle sets the gravity term, and the intake translates rather
     * than rotates, so less of its mass acts as rotational inertia.
     */
    FOUR_BAR(0.25, KilogramSquareMeters.of(0.08), Inches.of(10.0));

    /** Gravity feedforward at horizontal, volts. */
    public final double kG;

    public final MomentOfInertia simMoi;
    public final Distance simLength;

    PivotType(double kG, MomentOfInertia simMoi, Distance simLength) {
      this.kG = kG;
      this.simMoi = simMoi;
      this.simLength = simLength;
    }
  }

  /** Which intake this robot has. */
  public static final PivotType PIVOT_TYPE = PivotType.SLAPDOWN;

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  /** Pivot constants. */
  public static final class Pivot {
    private Pivot() {}

    public static final int MOTOR_ID = 25;
    public static final int CANCODER_ID = 26;
    public static final boolean MOTOR_INVERTED = false;
    public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
    /** Set so the CANcoder reads 0 with the intake level. */
    public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

    /** Motor rotations per pivot (or crank) rotation. */
    public static final double GEAR_RATIO = 45.0;

    public static final Angle MIN_ANGLE = Degrees.of(-10.0);
    public static final Angle MAX_ANGLE = Degrees.of(110.0);

    public static final Current STATOR_LIMIT = Amps.of(50.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    public static final double KS = 0.15;
    public static final double KV = 5.0;
    public static final double KA = 0.05;
    public static final double KP = 50.0;
    public static final double KD = 1.0;

    public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
    public static final AngularAcceleration ACCELERATION = RotationsPerSecondPerSecond.of(5.0);

    public static final Angle TOLERANCE = Degrees.of(2.0);
    public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
    public static final Angle SETPOINT_DEADBAND = Degrees.of(0.1);
    public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
    public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(3.0);
    public static final Current JAM_CURRENT = Amps.of(40.0);
    public static final Time JAM_DEBOUNCE = Seconds.of(0.4);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
    public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10.0);

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final Angle SIM_STARTING_ANGLE = MAX_ANGLE;
  }

  /** Roller constants. */
  public static final class Rollers {
    private Rollers() {}

    public static final int MOTOR_ID = 27;
    public static final boolean MOTOR_INVERTED = false;
    /** Motor rotations per roller rotation. */
    public static final double GEAR_RATIO = 2.0;

    public static final Current STATOR_LIMIT = Amps.of(60.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    public static final Voltage INTAKE_VOLTAGE = Volts.of(8.0);
    public static final Voltage EJECT_VOLTAGE = Volts.of(-6.0);
    public static final Voltage HOLD_VOLTAGE = Volts.of(1.0);

    /** Current spikes during spin-up are ignored for this long. */
    public static final Time SPINUP_GRACE = Seconds.of(0.25);

    public static final Current PIECE_CURRENT = Amps.of(35.0);
    public static final AngularVelocity PIECE_VELOCITY = RotationsPerSecond.of(2.0);
    public static final Time PIECE_DEBOUNCE = Seconds.of(0.1);
    /** Ejecting this long clears the held piece. */
    public static final Time EJECT_TIME = Seconds.of(0.5);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(6.0), Seconds.of(8.0));

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.001);
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakePivotIO.java`
```java
package frc.robot.subsystems.rotatingintake;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Intake pivot hardware abstraction. The default methods do nothing (replay IO). */
public interface IntakePivotIO {
  @AutoLog
  class IntakePivotIOInputs {
    public boolean motorConnected = false;
    public boolean encoderConnected = false;
    public Angle position = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Angle absolutePosition = Radians.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(IntakePivotIOInputs inputs) {}

  default void setPosition(Angle angle) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakePivotIOTalonFX.java`
```java
package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.*;
import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Pivot.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Intake pivot on one Kraken with a fused CANcoder, Motion Magic with FOC. */
public class IntakePivotIOTalonFX implements IntakePivotIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
  protected final CANcoder encoder = new CANcoder(CANCODER_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Rotations)};

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();
  private final StatusSignal<Angle> absolutePosition = encoder.getAbsolutePosition();

  public IntakePivotIOTalonFX() {
    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.MagnetOffset = CANCODER_OFFSET.in(Rotations);
    encoderConfig.MagnetSensor.SensorDirection =
        CANCODER_CLOCKWISE_POSITIVE
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, encoderConfig);

    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.FeedbackRemoteSensorID = CANCODER_ID;
    config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    config.Feedback.RotorToSensorRatio = GEAR_RATIO;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kG = PIVOT_TYPE.kG;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ANGLE.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ANGLE.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature, absolutePosition);
    // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, encoder.getPosition(), encoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(motor, encoder);
  }

  @Override
  public void updateInputs(IntakePivotIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position,
        velocity,
        appliedVoltage,
        statorCurrent,
        supplyCurrent,
        temperature,
        absolutePosition);
    inputs.motorConnected = motor.isConnected();
    inputs.encoderConnected = encoder.isConnected();
    inputs.position = position.getValue();
    inputs.velocity = velocity.getValue();
    inputs.absolutePosition = absolutePosition.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Angle angle) {
    double rotations = angle.in(Rotations);
    sender.sendIfMoved(positionRequest.withPosition(rotations), positionDeadbands, rotations);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakePivotIOSim.java`
```java
package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.*;
import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Pivot.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/** Simulated intake pivot: real TalonFX IO plus a SingleJointedArmSim sized by PIVOT_TYPE. */
public class IntakePivotIOSim extends IntakePivotIOTalonFX {
  private final SingleJointedArmSim physics =
      new SingleJointedArmSim(
          SIM_MOTOR,
          GEAR_RATIO,
          PIVOT_TYPE.simMoi.in(KilogramSquareMeters),
          PIVOT_TYPE.simLength.in(Meters),
          MIN_ANGLE.in(Radians),
          MAX_ANGLE.in(Radians),
          true,
          SIM_STARTING_ANGLE.in(Radians));
  private final TalonFXSimState motorSim = motor.getSimState();
  private final CANcoderSimState encoderSim = encoder.getSimState();

  public IntakePivotIOSim() {
    motorSim.Orientation =
        MOTOR_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    encoderSim.Orientation =
        CANCODER_CLOCKWISE_POSITIVE
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(IntakePivotIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderSim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double rotations = Radians.of(physics.getAngle()).in(Rotations);
    double rotationsPerSecond = RadiansPerSecond.of(physics.getVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(rotations * GEAR_RATIO);
    motorSim.setRotorVelocity(rotationsPerSecond * GEAR_RATIO);
    encoderSim.setRawPosition(rotations - CANCODER_OFFSET.in(Rotations));
    encoderSim.setVelocity(rotationsPerSecond);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakePivot.java`
```java
package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Pivot.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2024 Crescendo-style intake pivot (slapdown or four-bar, see {@code PIVOT_TYPE}) driven by its own
 * state machine. States match {@code Arm}: DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID.
 */
public class IntakePivot implements Mechanism {
  /** Named angles from horizontal. */
  public enum Goal {
    STOW(Degrees.of(105.0)),
    DEPLOYED(Degrees.of(-5.0)),
    HANDOFF(Degrees.of(80.0));

    private final Angle angle;

    Goal(Angle angle) {
      this.angle = angle;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final IntakePivotIO io;
  private final IntakePivotIOInputsAutoLogged inputs = new IntakePivotIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("intakepivot-disconnected", "Intake pivot motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("intakepivot-jammed", "Intake pivot jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Angle heldAngle = null;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public IntakePivot(IntakePivotIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "IntakePivot", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldAngle != null) {
      goal = newGoal;
      heldAngle = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public Angle getAngle() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("IntakePivot GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("IntakePivot Hold " + target);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("IntakePivot", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("IntakePivot/State", state);
    Logger.recordOutput("IntakePivot/Goal", goal);
    Logger.recordOutputMeasure("IntakePivot/TargetAngle", targetAngle());
    Logger.recordOutput("IntakePivot/AtGoal", atGoal);
    Logger.recordOutput("IntakePivot/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean barelyMoving =
          inputs.velocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond);
      if (jamDetector.update(inputs.statorCurrent, barelyMoving)
          || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState() {
    if (!inputs.motorConnected || !inputs.encoderConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    boolean inTolerance = inputs.position.isNear(targetAngle(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> io.setPosition(targetAngle());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private Angle targetAngle() {
    Angle target = heldAngle != null ? heldAngle : goal.angle;
    return Radians.of(
        Math.clamp(target.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians)));
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    heldAngle = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakeRollersIO.java`
```java
package frc.robot.subsystems.rotatingintake;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Intake roller hardware abstraction. The default methods do nothing (replay IO). */
public interface IntakeRollersIO {
  @AutoLog
  class IntakeRollersIOInputs {
    public boolean connected = false;
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(IntakeRollersIOInputs inputs) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakeRollersIOTalonFX.java`
```java
package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.*;
import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Rollers.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Intake rollers on one Kraken, voltage control with FOC. */
public class IntakeRollersIOTalonFX implements IntakeRollersIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);

  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);

  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

  public IntakeRollersIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    PhoenixUtil.applyConfig(motor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    ParentDevice.optimizeBusUtilizationForAll(motor);
  }

  @Override
  public void updateInputs(IntakeRollersIOInputs inputs) {
    BaseStatusSignal.refreshAll(velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.connected = motor.isConnected();
    inputs.velocity = velocity.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakeRollersIOSim.java`
```java
package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Rollers.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/** Simulated rollers: real TalonFX IO plus a DCMotorSim. No game pieces are simulated. */
public class IntakeRollersIOSim extends IntakeRollersIOTalonFX {
  private final DCMotorSim physics =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(
              SIM_MOTOR, SIM_MOI.in(KilogramSquareMeters), GEAR_RATIO),
          SIM_MOTOR);
  private final TalonFXSimState motorSim = motor.getSimState();

  public IntakeRollersIOSim() {
    motorSim.Orientation =
        MOTOR_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(IntakeRollersIOInputs inputs) {
    motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());
    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));
    motorSim.setRawRotorPosition(
        Radians.of(physics.getAngularPosition()).in(Rotations) * GEAR_RATIO);
    motorSim.setRotorVelocity(
        RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond) * GEAR_RATIO);
    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/rotatingintake/IntakeRollers.java`
```java
package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Rollers.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * Intake rollers with game piece detection, driven by their own state machine.
 *
 * <ul>
 *   <li>{@code IDLE}: no piece; neutral (coast).
 *   <li>{@code INTAKING}: intake voltage until a stall marks a piece.
 *   <li>{@code HAS_PIECE}: hold voltage keeps the piece seated.
 *   <li>{@code EJECTING}: eject voltage; the piece is cleared after the eject time.
 *   <li>{@code FAULT} / {@code DISABLED} / {@code SYSID}: as for the other mechanisms.
 * </ul>
 */
public class IntakeRollers implements Mechanism {
  public enum Goal {
    IDLE,
    INTAKE,
    EJECT,
    /** Treat the intake as holding a piece (for example a preload) and hold it. */
    HOLD
  }

  public enum State {
    DISABLED,
    FAULT,
    IDLE,
    INTAKING,
    HAS_PIECE,
    EJECTING,
    SYSID
  }

  private final IntakeRollersIO io;
  private final IntakeRollersIOInputsAutoLogged inputs = new IntakeRollersIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;
  private final StallDetector pieceDetector = new StallDetector(PIECE_CURRENT, PIECE_DEBOUNCE);
  private final Timer stateTimer = new Timer();
  private final Alert disconnectedAlert =
      new Alert("rotatingintake-rollers-disconnected", "Rotating intake roller motor disconnected.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.IDLE;
  private boolean hasPiece = false;
  private boolean sysIdActive = false;

  public IntakeRollers(IntakeRollersIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "RotatingIntake/Rollers",
            this,
            this::runSysIdVoltage,
            () -> sysIdActive = false,
            direction -> false,
            SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal == Goal.HOLD) {
      hasPiece = true;
    }
    goal = newGoal;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean hasGamePiece() {
    return hasPiece;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  /** Holds a goal while the command runs, then returns to IDLE. */
  public Command hold(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("RotatingIntakeRollers Hold " + target);
  }

  /** Intakes until a piece is detected, then idles (which keeps holding it). */
  public Command intakeUntilPiece() {
    return run(coroutine -> {
          setGoal(Goal.INTAKE);
          coroutine.waitUntil(this::hasGamePiece);
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("RotatingIntakeRollers Intake Until Piece");
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("RotatingIntake/Rollers", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    Logger.recordOutput("RotatingIntake/Rollers/State", state);
    Logger.recordOutput("RotatingIntake/Rollers/Goal", goal);
    Logger.recordOutput("RotatingIntake/Rollers/HasPiece", hasPiece);
    Logger.recordOutput("RotatingIntake/Rollers/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (state == State.INTAKING && stateTimer.hasElapsed(SPINUP_GRACE)) {
      boolean barelyMoving =
          inputs.velocity.abs(RotationsPerSecond) < PIECE_VELOCITY.in(RotationsPerSecond);
      if (pieceDetector.update(inputs.statorCurrent, barelyMoving)) {
        hasPiece = true;
      }
    } else {
      pieceDetector.reset();
    }
    if (state == State.EJECTING && stateTimer.hasElapsed(EJECT_TIME)) {
      hasPiece = false;
    }
  }

  private State nextState() {
    if (!inputs.connected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    return switch (goal) {
      case EJECT -> State.EJECTING;
      case INTAKE -> hasPiece ? State.HAS_PIECE : State.INTAKING;
      case IDLE, HOLD -> hasPiece ? State.HAS_PIECE : State.IDLE;
    };
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, IDLE -> io.stop();
      case INTAKING -> io.setVoltage(INTAKE_VOLTAGE);
      case HAS_PIECE -> io.setVoltage(HOLD_VOLTAGE);
      case EJECTING -> io.setVoltage(EJECT_VOLTAGE);
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/subsystems/rotatingintake
git commit -m "feat(rotatingintake): add 2024 Crescendo slapdown/four-bar pivot and rollers with piece detection"
```

---

### Task 7: Extension intake (2026 REBUILT) — linear extension + rollers

**Files:**
- Create in `src/main/java/frc/robot/subsystems/extensionintake/`: `ExtensionIntakeConstants.java`, `IntakeExtensionIO.java`, `IntakeExtensionIOTalonFX.java`, `IntakeExtensionIOSim.java`, `IntakeExtension.java`, and this package's own `IntakeRollersIO.java`, `IntakeRollersIOTalonFX.java`, `IntakeRollersIOSim.java`, `IntakeRollers.java`

**Interfaces:**
- Consumes: Task 2 lib; Task 6 roller files (copied, not referenced).
- Produces:
  - `new IntakeExtension(IntakeExtensionIO)`; `IntakeExtension.Goal {STOW, INTAKE, AGITATE}`; `IntakeExtension.State {DISABLED, FAULT, HOMING, MOVING, AT_GOAL, JAMMED, SYSID}`; `setGoal`, `getGoal`, `getState`, `atGoal`, `Distance getExtension()`, `getSysIdRoutine`, `goTo`, `hold`, `rehome`, `sysIdAll`
  - `frc.robot.subsystems.extensionintake.IntakeRollers` with the same API as Task 6's rollers (`Goal {IDLE, INTAKE, EJECT, HOLD}`, `hold`, `intakeUntilPiece`, `hasGamePiece`, `getSysIdRoutine`), logging under `ExtensionIntake/Rollers`.

- [ ] **Step 1: Write the extension files**

File: `src/main/java/frc/robot/subsystems/extensionintake/ExtensionIntakeConstants.java`
```java
package frc.robot.subsystems.extensionintake;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Extension intake constants from 2064's 2026 REBUILT robot: a rack-and-pinion slide (14T, 10 DP
 * pinion, 12:1) with rollers. PLACEHOLDER VALUES beyond the 2026 geometry: tune on the robot.
 */
public final class ExtensionIntakeConstants {
  private ExtensionIntakeConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  /** Slide constants. */
  public static final class Extension {
    private Extension() {}

    public static final int MOTOR_ID = 30;
    public static final boolean MOTOR_INVERTED = false;

    /** Motor rotations per pinion rotation. */
    public static final double GEAR_RATIO = 12.0;
    /** 14T pinion at 10 DP. */
    public static final Distance PINION_PITCH_DIAMETER = Inches.of(1.4);

    public static final Distance DISTANCE_PER_ROTATION =
        Meters.of(Math.PI * PINION_PITCH_DIAMETER.in(Meters));

    public static final Distance MIN_EXTENSION = Inches.of(0.0);
    public static final Distance MAX_EXTENSION = Inches.of(4.5);

    public static final Current STATOR_LIMIT = Amps.of(50.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    // Slot 0 gains (position unit: meters of extension)
    public static final double KS = 0.15;
    public static final double KV = 6.0;
    public static final double KA = 0.05;
    public static final double KP = 120.0;
    public static final double KD = 1.0;

    public static final LinearVelocity CRUISE_VELOCITY = InchesPerSecond.of(40.0);
    public static final LinearAcceleration ACCELERATION = InchesPerSecondPerSecond.of(200.0);

    public static final Distance TOLERANCE = Inches.of(0.15);
    public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
    public static final Distance SETPOINT_DEADBAND = Inches.of(0.02);
    public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
    public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.3);
    public static final Current JAM_CURRENT = Amps.of(40.0);
    public static final Time JAM_DEBOUNCE = Seconds.of(0.4);

    public static final Voltage HOMING_VOLTAGE = Volts.of(-1.0);
    public static final Current HOMING_CURRENT = Amps.of(20.0);
    public static final Time HOMING_DEBOUNCE = Seconds.of(0.2);
    public static final Time HOMING_TIMEOUT = Seconds.of(3.0);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2.0), Seconds.of(5.0));
    public static final Distance SYSID_LIMIT_MARGIN = Inches.of(0.5);

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final Mass SIM_MASS = Pounds.of(6.0);
  }

  /** Roller constants. */
  public static final class Rollers {
    private Rollers() {}

    public static final int MOTOR_ID = 31;
    public static final boolean MOTOR_INVERTED = false;
    public static final double GEAR_RATIO = 1.5;

    public static final Current STATOR_LIMIT = Amps.of(60.0);
    public static final Current SUPPLY_LIMIT = Amps.of(40.0);

    public static final Voltage INTAKE_VOLTAGE = Volts.of(7.8);
    public static final Voltage EJECT_VOLTAGE = Volts.of(-3.0);
    public static final Voltage HOLD_VOLTAGE = Volts.of(0.0);

    public static final Time SPINUP_GRACE = Seconds.of(0.25);
    public static final Current PIECE_CURRENT = Amps.of(40.0);
    public static final AngularVelocity PIECE_VELOCITY = RotationsPerSecond.of(2.0);
    public static final Time PIECE_DEBOUNCE = Seconds.of(0.1);
    public static final Time EJECT_TIME = Seconds.of(0.5);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(6.0), Seconds.of(8.0));

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.001);
  }
}
```

File: `src/main/java/frc/robot/subsystems/extensionintake/IntakeExtensionIO.java`
```java
package frc.robot.subsystems.extensionintake;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Intake slide hardware abstraction. The default methods do nothing (replay IO). */
public interface IntakeExtensionIO {
  @AutoLog
  class IntakeExtensionIOInputs {
    public boolean connected = false;
    /** True when the motor rebooted since the last loop; its position is no longer valid. */
    public boolean motorReset = false;

    public Distance position = Meters.zero();
    public LinearVelocity velocity = MetersPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(IntakeExtensionIOInputs inputs) {}

  default void setPosition(Distance extension) {}

  default void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  default void stop() {}

  default void resetPosition(Distance extension) {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/extensionintake/IntakeExtensionIOTalonFX.java`
```java
package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.*;
import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Extension.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Rack-and-pinion intake slide on one Kraken, Motion Magic with FOC. The Talon's "rotations" are
 * meters of extension.
 */
public class IntakeExtensionIOTalonFX implements IntakeExtensionIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Meters)};

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

  public IntakeExtensionIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(MetersPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(MetersPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_EXTENSION.in(Meters);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_EXTENSION.in(Meters);
    PhoenixUtil.applyConfig(motor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    ParentDevice.optimizeBusUtilizationForAll(motor);
  }

  @Override
  public void updateInputs(IntakeExtensionIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.connected = motor.isConnected();
    inputs.motorReset = motor.hasResetOccurred();
    inputs.position = Meters.of(position.getValueAsDouble());
    inputs.velocity = MetersPerSecond.of(velocity.getValueAsDouble());
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Distance extension) {
    double meters = extension.in(Meters);
    sender.sendIfMoved(positionRequest.withPosition(meters), positionDeadbands, meters);
  }

  @Override
  public void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    sender.send(
        voltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits),
        voltage.in(Volts),
        ignoreSoftLimits ? 1.0 : 0.0);
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public void resetPosition(Distance extension) {
    motor.setPosition(extension.in(Meters));
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/extensionintake/IntakeExtensionIOSim.java`
```java
package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Extension.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/** Simulated slide: real TalonFX IO plus an ElevatorSim with gravity off (horizontal). */
public class IntakeExtensionIOSim extends IntakeExtensionIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);

  private final ElevatorSim physics =
      new ElevatorSim(
          SIM_MOTOR,
          GEAR_RATIO,
          SIM_MASS.in(Kilograms),
          DISTANCE_PER_ROTATION.in(Meters) / (2.0 * Math.PI),
          MIN_EXTENSION.in(Meters),
          MAX_EXTENSION.in(Meters),
          false,
          MIN_EXTENSION.in(Meters));
  private final TalonFXSimState motorSim = motor.getSimState();

  public IntakeExtensionIOSim() {
    motorSim.Orientation =
        MOTOR_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(IntakeExtensionIOInputs inputs) {
    motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());
    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));
    motorSim.setRawRotorPosition(physics.getPosition() * ROTOR_ROTATIONS_PER_METER);
    motorSim.setRotorVelocity(physics.getVelocity() * ROTOR_ROTATIONS_PER_METER);
    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/extensionintake/IntakeExtension.java`
```java
package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Extension.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style intake slide driven by its own state machine. Same states as the elevator:
 * DISABLED, FAULT, HOMING (retract into the hardstop until it stalls, then zero), MOVING, AT_GOAL,
 * JAMMED, SYSID. Homing replaces the 2026 code's assumption that the slide is retracted at boot.
 */
public class IntakeExtension implements Mechanism {
  public enum Goal {
    STOW(Inches.of(0.0)),
    INTAKE(Inches.of(4.1)),
    /** Half extension; shuffle game pieces toward the indexer. */
    AGITATE(Inches.of(2.05));

    private final Distance extension;

    Goal(Distance extension) {
      this.extension = extension;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    HOMING,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final IntakeExtensionIO io;
  private final IntakeExtensionIOInputsAutoLogged inputs = new IntakeExtensionIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("intakeextension-disconnected", "Intake extension motor disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "intakeextension-jammed",
          "Intake extension jammed or failed to home. Set a new goal or rehome.",
          Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Distance heldExtension = null;
  private boolean homed = false;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public IntakeExtension(IntakeExtensionIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "IntakeExtension",
            this,
            this::runSysIdVoltage,
            this::endSysId,
            this::atSysIdLimit,
            SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldExtension != null) {
      goal = newGoal;
      heldExtension = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public Distance getExtension() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("IntakeExtension GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("IntakeExtension Hold " + target);
  }

  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed);
        })
        .named("IntakeExtension Rehome");
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("IntakeExtension", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("IntakeExtension/State", state);
    Logger.recordOutput("IntakeExtension/Goal", goal);
    Logger.recordOutputMeasure("IntakeExtension/TargetExtension", targetExtension());
    Logger.recordOutput("IntakeExtension/AtGoal", atGoal);
    Logger.recordOutput("IntakeExtension/Homed", homed);
    Logger.recordOutput("IntakeExtension/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (inputs.motorReset) {
      homed = false;
    }
    boolean barelyMoving =
        inputs.velocity.abs(MetersPerSecond) < STALL_VELOCITY.in(MetersPerSecond);

    if (state == State.HOMING) {
      if (homingDetector.update(inputs.statorCurrent, barelyMoving)) {
        io.resetPosition(MIN_EXTENSION);
        homed = true;
        homingDetector.reset();
      } else if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
        jammed = true;
      }
    } else {
      homingDetector.reset();
    }

    if (state == State.MOVING) {
      if (jamDetector.update(inputs.statorCurrent, barelyMoving)
          || stateTimer.hasElapsed(MOVE_TIMEOUT)) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState() {
    if (!inputs.connected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    if (!homed) {
      return State.HOMING;
    }
    boolean inTolerance = inputs.position.isNear(targetExtension(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case HOMING -> io.setVoltage(HOMING_VOLTAGE, true);
      case MOVING, AT_GOAL -> io.setPosition(targetExtension());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private Distance targetExtension() {
    Distance target = heldExtension != null ? heldExtension : goal.extension;
    return Meters.of(
        Math.clamp(target.in(Meters), MIN_EXTENSION.in(Meters), MAX_EXTENSION.in(Meters)));
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage, false);
  }

  private void endSysId() {
    sysIdActive = false;
    heldExtension = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    if (!homed) {
      return true;
    }
    double meters = inputs.position.in(Meters);
    double margin = SYSID_LIMIT_MARGIN.in(Meters);
    return direction == Direction.FORWARD
        ? meters >= MAX_EXTENSION.in(Meters) - margin
        : meters <= MIN_EXTENSION.in(Meters) + margin;
  }
}
```

- [ ] **Step 2: Create this package's own rollers by copying Task 6's and retargeting them**

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets/src/main/java/frc/robot/subsystems
for f in IntakeRollersIO IntakeRollersIOTalonFX IntakeRollersIOSim IntakeRollers; do
  sed -e 's/package frc.robot.subsystems.rotatingintake;/package frc.robot.subsystems.extensionintake;/' \
      -e 's/frc.robot.subsystems.rotatingintake.RotatingIntakeConstants/frc.robot.subsystems.extensionintake.ExtensionIntakeConstants/g' \
      -e 's#"RotatingIntake/Rollers#"ExtensionIntake/Rollers#g' \
      -e 's/rotatingintake-rollers-disconnected/extensionintake-rollers-disconnected/' \
      -e 's/Rotating intake roller motor disconnected./Extension intake roller motor disconnected./' \
      -e 's/RotatingIntakeRollers /ExtensionIntakeRollers /g' \
      rotatingintake/$f.java > extensionintake/$f.java
done
grep -rn "rotatingintake\|RotatingIntake" extensionintake/ || echo "clean"
```

Expected: `clean`.

- [ ] **Step 3: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 4: Commit**

```bash
git add src/main/java/frc/robot/subsystems/extensionintake
git commit -m "feat(extensionintake): add 2026 REBUILT rack-and-pinion intake with current homing and rollers"
```

---
### Task 8: Shooter (2026 REBUILT) — flywheel, hood, shot map

**Files:**
- Create in `src/main/java/frc/robot/subsystems/shooter/`: `ShooterConstants.java`, `ShotMap.java`, `FlywheelIO.java`, `FlywheelIOTalonFX.java`, `FlywheelIOSim.java`, `Flywheel.java`, `HoodIO.java`, `HoodIOTalonFX.java`, `HoodIOSim.java`, `Hood.java`

**Interfaces:**
- Consumes: Task 2 lib; Task 1 `Constants`.
- Produces:
  - `ShotMap.ShotParameters(AngularVelocity flywheelSpeed, Angle hoodAngle)`; `ShotMap put(Distance, AngularVelocity, Angle)`; `ShotParameters get(Distance)`; `ShooterConstants.SHOT_MAP`
  - `new Flywheel(FlywheelIO)`; `Flywheel.Goal {IDLE, TRACKING}`; `Flywheel.State {DISABLED, FAULT, IDLE, SPINUP, AT_SPEED, RECOVERING, SYSID}`; `setGoal`, `setTrackingSupplier(Supplier<AngularVelocity>)`, `getGoal`, `getState`, `boolean atSpeed()`, `AngularVelocity getVelocity()`, `int getShotCount()`, `getSysIdRoutine`, `spinUp()`, `hold(Goal)`, `sysIdAll`
  - `new Hood(HoodIO)`; `Hood.Goal {STOW, TRACKING}`; `Hood.State {DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID}`; `setGoal`, `setTrackingSupplier(Supplier<Angle>)`, `getGoal`, `getState`, `atGoal`, `Angle getAngle()`, `getSysIdRoutine`, `goTo`, `hold`, `sysIdAll`

Flywheel behaviour: `IDLE` sends one neutral request and coasts. While tracking, `SPINUP` → `AT_SPEED` (debounced) → `RECOVERING` when speed drops out of tolerance; a drop while the target is unchanged counts as a shot (`Flywheel/ShotCount`). After SysId the flywheel goes to `IDLE`.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java`
```java
package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Shooter constants from 2064's 2026 REBUILT robot (two Kraken flywheel, Kraken X44 hood).
 * PLACEHOLDER VALUES beyond the 2026 numbers: tune on the robot.
 */
public final class ShooterConstants {
  private ShooterConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  /** Distance to target → flywheel speed and hood angle. Example 2026-style points. */
  public static final ShotMap SHOT_MAP =
      new ShotMap()
          .put(Meters.of(1.5), RPM.of(2600.0), Degrees.of(2.0))
          .put(Meters.of(2.5), RPM.of(3000.0), Degrees.of(6.0))
          .put(Meters.of(3.5), RPM.of(3500.0), Degrees.of(10.0))
          .put(Meters.of(4.5), RPM.of(4000.0), Degrees.of(14.0))
          .put(Meters.of(5.5), RPM.of(4600.0), Degrees.of(18.0));

  /** Flywheel constants. */
  public static final class FlywheelConstants {
    private FlywheelConstants() {}

    public static final int LEADER_ID = 35;
    public static final int FOLLOWER_ID = 36;
    public static final boolean LEADER_INVERTED = true;
    public static final boolean FOLLOWER_OPPOSED = true;
    /** Motor rotations per flywheel rotation. */
    public static final double GEAR_RATIO = 1.0;

    public static final Current STATOR_LIMIT = Amps.of(100.0);
    public static final Current SUPPLY_LIMIT = Amps.of(60.0);

    // Slot 0 gains (velocity unit: flywheel rotations per second)
    public static final double KS = 0.20;
    public static final double KV = 0.12;
    public static final double KA = 0.01;
    public static final double KP = 0.30;

    public static final AngularVelocity MAX_VELOCITY = RPM.of(5500.0);
    public static final AngularVelocity TOLERANCE = RPM.of(100.0);
    public static final Time AT_SPEED_DEBOUNCE = Seconds.of(0.1);
    public static final AngularVelocity SETPOINT_DEADBAND = RPM.of(10.0);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(7.0), Seconds.of(10.0));
    /** SysId tests stop above this speed. */
    public static final AngularVelocity SYSID_MAX_VELOCITY = RPM.of(5000.0);

    public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.002);
  }

  /** Hood constants. Hood angle 0 = flattest shot. */
  public static final class HoodConstants {
    private HoodConstants() {}

    public static final int MOTOR_ID = 37;
    public static final int CANCODER_ID = 38;
    public static final boolean MOTOR_INVERTED = false;
    public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
    public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

    /** Motor rotations per hood rotation (24:12 then 160:10). */
    public static final double GEAR_RATIO = (24.0 / 12.0) * (160.0 / 10.0);

    public static final Angle MIN_ANGLE = Degrees.of(0.0);
    public static final Angle MAX_ANGLE = Degrees.of(19.5);
    /** Hood angle at which its center of mass is level (for Arm_Cosine). */
    public static final Angle GRAVITY_OFFSET = Degrees.of(-30.0);

    public static final Current STATOR_LIMIT = Amps.of(20.0);
    public static final Current SUPPLY_LIMIT = Amps.of(20.0);

    public static final double KS = 0.10;
    public static final double KG = 0.10;
    public static final double KV = 3.0;
    public static final double KA = 0.02;
    public static final double KP = 120.0;
    public static final double KD = 1.0;

    public static final AngularVelocity CRUISE_VELOCITY = DegreesPerSecond.of(900.0);
    public static final AngularAcceleration ACCELERATION = DegreesPerSecondPerSecond.of(1800.0);

    public static final Angle TOLERANCE = Degrees.of(0.5);
    public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
    public static final Angle SETPOINT_DEADBAND = Degrees.of(0.1);
    public static final Time MOVE_TIMEOUT = Seconds.of(1.0);
    public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
    public static final Current JAM_CURRENT = Amps.of(18.0);
    public static final Time JAM_DEBOUNCE = Seconds.of(0.3);

    public static final SysIdRoutine.Config SYSID_CONFIG =
        new SysIdRoutine.Config(Volts.of(0.25).per(Second), Volts.of(1.0), Seconds.of(5.0));
    public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(2.0);

    public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX44Foc(1);
    public static final Distance SIM_LENGTH = Inches.of(6.0);
    public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.007);
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/ShotMap.java`
```java
package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/** Interpolating lookup from distance to target to flywheel speed and hood angle. */
public final class ShotMap {
  /** One shot setpoint. */
  public record ShotParameters(AngularVelocity flywheelSpeed, Angle hoodAngle) {}

  private final InterpolatingDoubleTreeMap speedRpmByMeters = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap hoodDegreesByMeters = new InterpolatingDoubleTreeMap();

  /** Adds a measured shot. Returns this map for chaining. */
  public ShotMap put(Distance distance, AngularVelocity flywheelSpeed, Angle hoodAngle) {
    speedRpmByMeters.put(distance.in(Meters), flywheelSpeed.in(RPM));
    hoodDegreesByMeters.put(distance.in(Meters), hoodAngle.in(Degrees));
    return this;
  }

  /** Interpolated shot for a distance (clamped to the measured range). */
  public ShotParameters get(Distance distance) {
    double meters = distance.in(Meters);
    return new ShotParameters(
        RPM.of(speedRpmByMeters.get(meters)), Degrees.of(hoodDegreesByMeters.get(meters)));
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/FlywheelIO.java`
```java
package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Flywheel hardware abstraction. The default methods do nothing (replay IO). */
public interface FlywheelIO {
  @AutoLog
  class FlywheelIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(FlywheelIOInputs inputs) {}

  /** Closed-loop velocity. Only sent when the target moves past the setpoint deadband. */
  default void setVelocity(AngularVelocity velocity) {}

  default void setVoltage(Voltage voltage) {}

  /** Neutral output; the flywheel coasts down. */
  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/FlywheelIOTalonFX.java`
```java
package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;
import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Flywheel on a leader and follower Kraken, VelocityVoltage with FOC. */
public class FlywheelIOTalonFX implements FlywheelIO {
  protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
  protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(leader);
  private final double[] velocityDeadbands = {SETPOINT_DEADBAND.in(RotationsPerSecond)};

  private final StatusSignal<AngularVelocity> velocity = leader.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = leader.getDeviceTemp();

  public FlywheelIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        LEADER_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    PhoenixUtil.applyConfig(leader, config);
    PhoenixUtil.applyConfig(follower, config);

    // Sent once; Phoenix keeps re-sending it in the background.
    follower.setControl(
        new Follower(
            LEADER_ID,
            FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, leader.getDutyCycle(), leader.getTorqueCurrent());
    ParentDevice.optimizeBusUtilizationForAll(leader, follower);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    BaseStatusSignal.refreshAll(velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.leaderConnected = leader.isConnected();
    inputs.followerConnected = follower.isConnected();
    inputs.velocity = velocity.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setVelocity(AngularVelocity target) {
    double rps = target.in(RotationsPerSecond);
    sender.sendIfMoved(velocityRequest.withVelocity(rps), velocityDeadbands, rps);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/FlywheelIOSim.java`
```java
package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;

/** Simulated flywheel: real TalonFX IO plus a WPILib FlywheelSim. */
public class FlywheelIOSim extends FlywheelIOTalonFX {
  private final FlywheelSim physics =
      new FlywheelSim(
          Models.flywheelFromPhysicalConstants(
              SIM_MOTORS, SIM_MOI.in(KilogramSquareMeters), GEAR_RATIO),
          SIM_MOTORS);
  private final TalonFXSimState leaderSim = leader.getSimState();
  private final TalonFXSimState followerSim = follower.getSimState();
  private double rotorRotations = 0.0;

  public FlywheelIOSim() {
    leaderSim.Orientation =
        LEADER_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    leaderSim.setSupplyVoltage(battery);
    followerSim.setSupplyVoltage(battery);

    double dt = Constants.LOOP_PERIOD.in(Seconds);
    physics.setInputVoltage(leaderSim.getMotorVoltage());
    physics.update(dt);

    double rotorRps =
        RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond) * GEAR_RATIO;
    rotorRotations += rotorRps * dt;
    leaderSim.setRawRotorPosition(rotorRotations);
    leaderSim.setRotorVelocity(rotorRps);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/Flywheel.java`
```java
package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style flywheel driven by its own state machine.
 *
 * <ul>
 *   <li>{@code IDLE}: one neutral request; the flywheel coasts.
 *   <li>{@code SPINUP}: tracking target, not yet in tolerance.
 *   <li>{@code AT_SPEED}: in tolerance for the debounce time.
 *   <li>{@code RECOVERING}: was at speed, dropped out of tolerance (a shot, or a target change).
 *   <li>{@code FAULT} / {@code DISABLED} / {@code SYSID}: as for the other mechanisms.
 * </ul>
 */
public class Flywheel implements Mechanism {
  public enum Goal {
    IDLE,
    /** Follow the speed from {@link #setTrackingSupplier} (normally the shot map). */
    TRACKING
  }

  public enum State {
    DISABLED,
    FAULT,
    IDLE,
    SPINUP,
    AT_SPEED,
    RECOVERING,
    SYSID
  }

  private final FlywheelIO io;
  private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;
  private final Debouncer atSpeedDebouncer = new Debouncer(AT_SPEED_DEBOUNCE.in(Seconds));
  private final Alert disconnectedAlert =
      new Alert("flywheel-disconnected", "Flywheel motor disconnected.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.IDLE;
  private Supplier<AngularVelocity> trackingSupplier = () -> RPM.zero();
  private boolean sysIdActive = false;
  private double atSpeedTargetRpm = 0.0;
  private int shotCount = 0;

  public Flywheel(FlywheelIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Flywheel", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    goal = newGoal;
  }

  /** Speed followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<AngularVelocity> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atSpeed() {
    return state == State.AT_SPEED;
  }

  public AngularVelocity getVelocity() {
    return inputs.velocity;
  }

  /** Shots detected since boot (speed dips while the target was steady). */
  public int getShotCount() {
    return shotCount;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  /** Starts tracking and finishes once at speed. The flywheel keeps tracking afterwards. */
  public Command spinUp() {
    return run(coroutine -> {
          setGoal(Goal.TRACKING);
          coroutine.waitUntil(this::atSpeed);
        })
        .named("Flywheel Spin Up");
  }

  /** Holds a goal while the command runs, then idles. */
  public Command hold(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("Flywheel Hold " + target);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Flywheel", inputs);

    AngularVelocity target = targetVelocity();
    State next = nextState(target);
    boolean shotDetected = false;
    if (next != state) {
      if (next == State.AT_SPEED) {
        atSpeedTargetRpm = target.in(RPM);
      }
      if (state == State.AT_SPEED && next == State.RECOVERING) {
        boolean dipped = inputs.velocity.in(RPM) < target.in(RPM) - TOLERANCE.in(RPM);
        boolean targetSteady = Math.abs(target.in(RPM) - atSpeedTargetRpm) < TOLERANCE.in(RPM);
        if (dipped && targetSteady) {
          shotCount++;
          shotDetected = true;
        }
      }
      state = next;
    }
    applyOutput(target);

    disconnectedAlert.set(state == State.FAULT);
    Logger.recordOutput("Flywheel/State", state);
    Logger.recordOutput("Flywheel/Goal", goal);
    Logger.recordOutputMeasure("Flywheel/TargetVelocity", target);
    Logger.recordOutput("Flywheel/AtSpeed", atSpeed());
    Logger.recordOutput("Flywheel/ShotDetected", shotDetected);
    Logger.recordOutput("Flywheel/ShotCount", shotCount);
    Logger.recordOutput("Flywheel/ControlSends", io.getControlSends());
  }

  private State nextState(AngularVelocity target) {
    if (!inputs.leaderConnected || !inputs.followerConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (goal == Goal.IDLE) {
      atSpeedDebouncer.calculate(false);
      return State.IDLE;
    }
    boolean inTolerance = inputs.velocity.isNear(target, TOLERANCE);
    if (atSpeedDebouncer.calculate(inTolerance)) {
      return State.AT_SPEED;
    }
    return state == State.AT_SPEED || state == State.RECOVERING ? State.RECOVERING : State.SPINUP;
  }

  private void applyOutput(AngularVelocity target) {
    switch (state) {
      case DISABLED, FAULT, IDLE -> io.stop();
      case SPINUP, AT_SPEED, RECOVERING -> io.setVelocity(target);
      case SYSID -> {
        // The SysId command drives the motors.
      }
    }
  }

  private AngularVelocity targetVelocity() {
    if (goal == Goal.IDLE) {
      return RPM.zero();
    }
    return RPM.of(Math.clamp(trackingSupplier.get().in(RPM), 0.0, MAX_VELOCITY.in(RPM)));
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    goal = Goal.IDLE;
  }

  private boolean atSysIdLimit(Direction direction) {
    return inputs.velocity.abs(RPM) >= SYSID_MAX_VELOCITY.in(RPM);
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/HoodIO.java`
```java
package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Hood hardware abstraction. The default methods do nothing (replay IO). */
public interface HoodIO {
  @AutoLog
  class HoodIOInputs {
    public boolean motorConnected = false;
    public boolean encoderConnected = false;
    public Angle position = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Angle absolutePosition = Radians.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(HoodIOInputs inputs) {}

  default void setPosition(Angle angle) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/HoodIOTalonFX.java`
```java
package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;
import static frc.robot.subsystems.shooter.ShooterConstants.HoodConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Hood on one Kraken X44 with a fused CANcoder, Motion Magic with FOC. */
public class HoodIOTalonFX implements HoodIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
  protected final CANcoder encoder = new CANcoder(CANCODER_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Rotations)};

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();
  private final StatusSignal<Angle> absolutePosition = encoder.getAbsolutePosition();

  public HoodIOTalonFX() {
    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.MagnetOffset = CANCODER_OFFSET.in(Rotations);
    encoderConfig.MagnetSensor.SensorDirection =
        CANCODER_CLOCKWISE_POSITIVE
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, encoderConfig);

    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.FeedbackRemoteSensorID = CANCODER_ID;
    config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    config.Feedback.RotorToSensorRatio = GEAR_RATIO;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kG = KG;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    config.Slot0.GravityArmPositionOffset = GRAVITY_OFFSET.in(Rotations);
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ANGLE.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ANGLE.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature, absolutePosition);
    // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, encoder.getPosition(), encoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(motor, encoder);
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position,
        velocity,
        appliedVoltage,
        statorCurrent,
        supplyCurrent,
        temperature,
        absolutePosition);
    inputs.motorConnected = motor.isConnected();
    inputs.encoderConnected = encoder.isConnected();
    inputs.position = position.getValue();
    inputs.velocity = velocity.getValue();
    inputs.absolutePosition = absolutePosition.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Angle angle) {
    double rotations = angle.in(Rotations);
    sender.sendIfMoved(positionRequest.withPosition(rotations), positionDeadbands, rotations);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/HoodIOSim.java`
```java
package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.HoodConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * Simulated hood: real TalonFX IO plus a SingleJointedArmSim. Gravity is off in the sim because
 * the hood's zero is not horizontal; the real robot uses the Arm_Cosine offset instead.
 */
public class HoodIOSim extends HoodIOTalonFX {
  private final SingleJointedArmSim physics =
      new SingleJointedArmSim(
          SIM_MOTOR,
          GEAR_RATIO,
          SIM_MOI.in(KilogramSquareMeters),
          SIM_LENGTH.in(Meters),
          MIN_ANGLE.in(Radians),
          MAX_ANGLE.in(Radians),
          false,
          MIN_ANGLE.in(Radians));
  private final TalonFXSimState motorSim = motor.getSimState();
  private final CANcoderSimState encoderSim = encoder.getSimState();

  public HoodIOSim() {
    motorSim.Orientation =
        MOTOR_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
    encoderSim.Orientation =
        CANCODER_CLOCKWISE_POSITIVE
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderSim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double rotations = Radians.of(physics.getAngle()).in(Rotations);
    double rotationsPerSecond = RadiansPerSecond.of(physics.getVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(rotations * GEAR_RATIO);
    motorSim.setRotorVelocity(rotationsPerSecond * GEAR_RATIO);
    encoderSim.setRawPosition(rotations - CANCODER_OFFSET.in(Rotations));
    encoderSim.setVelocity(rotationsPerSecond);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/shooter/Hood.java`
```java
package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.HoodConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style shooter hood driven by its own state machine. States match {@code Arm}:
 * DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID.
 */
public class Hood implements Mechanism {
  public enum Goal {
    STOW(Degrees.of(0.0)),
    /** Follow the angle from {@link #setTrackingSupplier} (normally the shot map). */
    TRACKING(null);

    private final Angle angle;

    Goal(Angle angle) {
      this.angle = angle;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private final HoodIO io;
  private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("hood-disconnected", "Hood motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("hood-jammed", "Hood jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Angle> trackingSupplier = () -> MIN_ANGLE;
  private Angle heldAngle = null;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Hood(HoodIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Hood", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldAngle != null) {
      goal = newGoal;
      heldAngle = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  public void setTrackingSupplier(Supplier<Angle> supplier) {
    trackingSupplier = supplier;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public Angle getAngle() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Hood GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Hood Hold " + target);
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);

    updateDetectors();
    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("Hood/State", state);
    Logger.recordOutput("Hood/Goal", goal);
    Logger.recordOutputMeasure("Hood/TargetAngle", targetAngle());
    Logger.recordOutput("Hood/AtGoal", atGoal);
    Logger.recordOutput("Hood/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean barelyMoving =
          inputs.velocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond);
      boolean stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (stalled || timedOut) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState() {
    if (!inputs.motorConnected || !inputs.encoderConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    boolean inTolerance = inputs.position.isNear(targetAngle(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> io.setPosition(targetAngle());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private Angle targetAngle() {
    Angle target;
    if (heldAngle != null) {
      target = heldAngle;
    } else if (goal == Goal.TRACKING) {
      target = trackingSupplier.get();
    } else {
      target = goal.angle;
    }
    return Radians.of(
        Math.clamp(target.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians)));
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    heldAngle = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/subsystems/shooter
git commit -m "feat(shooter): add 2026 REBUILT flywheel, hood, and shot map"
```

---
### Task 9: Turret (2026 REBUILT) — dual-CANcoder CRT or single CANcoder

**Files:**
- Create in `src/main/java/frc/robot/subsystems/turret/`: `TurretConstants.java`, `TurretIO.java`, `TurretIOTalonFX.java`, `TurretIOSim.java`, `Turret.java`

**Interfaces:**
- Consumes: Task 2 `CrtSolver`, `ControlSender`, `StallDetector`, `SysIdRoutine`, `PhoenixUtil`.
- Produces: `TurretConstants.SensorMode {DUAL_CANCODER_CRT, SINGLE_CANCODER}`, `TurretConstants.SENSOR_MODE`, `MIN_ANGLE`, `MAX_ANGLE`; `new Turret(TurretIO)`; `Turret.Goal {CENTER, TRACKING}`; `Turret.State {DISABLED, FAULT, MOVING, AT_GOAL, JAMMED, SYSID}`; `Turret.WrapResult(Angle angle, boolean reachable)`; `static WrapResult Turret.wrap(Rotation2d target, Angle current, Angle min, Angle max)`; `setGoal`, `setTrackingSupplier(Supplier<Rotation2d> robotRelativeTarget, Supplier<AngularVelocity> robotYawRate)`, `getGoal`, `getState`, `atGoal`, `Angle getAngle()`, `getSysIdRoutine`, `goTo`, `hold`, `reseed()`, `sysIdAll`.

Turret angle 0 = facing robot forward, positive = counter-clockwise from above. In CRT mode the motor encoder is seeded from the solver on the first loop where both CANcoders report valid data; until then (or if they disagree) the turret is in FAULT with an alert. In single-CANcoder mode the CANcoder is fused into the Kraken and no seeding is needed.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/turret/TurretConstants.java`
```java
package frc.robot.subsystems.turret;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.CrtSolver;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Turret constants from 2064's 2026 REBUILT robot (Kraken X44, 32:1, 13T/14T CANcoders on an 80T
 * drive gear). Angle 0 = facing robot forward, positive = counter-clockwise from above.
 * PLACEHOLDER VALUES beyond the 2026 numbers: tune on the robot.
 */
public final class TurretConstants {
  private TurretConstants() {}

  /** How the turret knows its absolute angle at boot. Each mode has its own travel limits. */
  public enum SensorMode {
    /** Two CANcoders on 13T and 14T gears meshed with the 80T drive gear, solved with CRT. */
    DUAL_CANCODER_CRT(Degrees.of(-10.0), Degrees.of(200.0)),
    /**
     * One CANcoder geared 1:1 with the turret, fused into the Kraken. It is only unique within one
     * rotation, so travel is kept to about 180 degrees.
     */
    SINGLE_CANCODER(Degrees.of(-90.0), Degrees.of(90.0));

    public final Angle min;
    public final Angle max;

    SensorMode(Angle min, Angle max) {
      this.min = min;
      this.max = max;
    }
  }

  public static final SensorMode SENSOR_MODE = SensorMode.DUAL_CANCODER_CRT;
  public static final Angle MIN_ANGLE = SENSOR_MODE.min;
  public static final Angle MAX_ANGLE = SENSOR_MODE.max;

  // Hardware
  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int MOTOR_ID = 40;
  public static final boolean MOTOR_INVERTED = false;
  /** Motor rotations per turret rotation. */
  public static final double GEAR_RATIO = 32.0;

  /** Encoder A: the 13T encoder in CRT mode, or the only encoder in single mode. */
  public static final int ENCODER_A_ID = 41;
  /** Encoder B: the 14T encoder (CRT mode only). */
  public static final int ENCODER_B_ID = 42;

  public static final boolean ENCODER_A_CLOCKWISE_POSITIVE = true;
  public static final boolean ENCODER_B_CLOCKWISE_POSITIVE = true;
  public static final Angle ENCODER_A_OFFSET = Rotations.of(-0.321);
  public static final Angle ENCODER_B_OFFSET = Rotations.of(-0.044);

  // CRT gearing
  public static final int DRIVE_GEAR_TEETH = 80;
  public static final int ENCODER_A_TEETH = 13;
  public static final int ENCODER_B_TEETH = 14;
  /**
   * Largest encoder B error accepted as a match. Adjacent candidates are 0.071 encoder rotations
   * apart for 13T/14T, so keep this well under 0.035.
   */
  public static final Angle CRT_MATCH_TOLERANCE = Rotations.of(0.025);

  public static final CrtSolver.Config CRT_CONFIG =
      new CrtSolver.Config(
          (double) DRIVE_GEAR_TEETH / ENCODER_A_TEETH,
          (double) DRIVE_GEAR_TEETH / ENCODER_B_TEETH,
          MIN_ANGLE,
          MAX_ANGLE,
          CRT_MATCH_TOLERANCE);

  // Current limits
  public static final Current STATOR_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_LIMIT = Amps.of(30.0);

  // Slot 0 gains (position unit: turret rotations)
  public static final double KS = 0.20;
  public static final double KV = 3.5;
  public static final double KA = 0.05;
  public static final double KP = 60.0;
  public static final double KD = 1.5;

  public static final AngularVelocity CRUISE_VELOCITY = DegreesPerSecond.of(900.0);
  public static final AngularAcceleration ACCELERATION = DegreesPerSecondPerSecond.of(1800.0);

  // State machine
  public static final Angle TOLERANCE = Degrees.of(0.5);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
  public static final Angle SETPOINT_DEADBAND = Degrees.of(0.2);
  public static final Voltage FEEDFORWARD_DEADBAND = Volts.of(0.1);
  public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
  public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final Current JAM_CURRENT = Amps.of(35.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.4);

  // Status signal rates
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // SysId
  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2.0), Seconds.of(6.0));
  public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(15.0);

  // Simulation
  public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX44Foc(1);
  public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.1);
  public static final Angle SIM_STARTING_ANGLE = Degrees.of(0.0);
}
```

File: `src/main/java/frc/robot/subsystems/turret/TurretIO.java`
```java
package frc.robot.subsystems.turret;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Turret hardware abstraction. The default methods do nothing (replay IO). */
public interface TurretIO {
  @AutoLog
  class TurretIOInputs {
    public boolean motorConnected = false;
    public boolean encoderAConnected = false;
    /** Always true in single-CANcoder mode. */
    public boolean encoderBConnected = false;
    /** Whether the motor position is absolute (CRT solved, or single-CANcoder mode). */
    public boolean seeded = false;

    public Angle position = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Angle encoderAAbsolute = Rotations.zero();
    public Angle encoderBAbsolute = Rotations.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Temperature temperature = Celsius.zero();
  }

  default void updateInputs(TurretIOInputs inputs) {}

  /** Motion Magic to an angle with a velocity feedforward (robot yaw compensation). */
  default void setPosition(Angle angle, Voltage feedforward) {}

  default void setVoltage(Voltage voltage) {}

  default void stop() {}

  /** Re-solves the absolute angle from the CANcoders (CRT mode). */
  default void reseed() {}

  default long getControlSends() {
    return 0;
  }
}
```

File: `src/main/java/frc/robot/subsystems/turret/TurretIOTalonFX.java`
```java
package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.CrtSolver;
import frc.robot.lib.PhoenixUtil;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.units.measure.*;

/**
 * Turret on one Kraken, Motion Magic with FOC. In CRT mode the motor's own encoder is seeded from
 * two CANcoders; in single mode one CANcoder is fused into the Kraken.
 */
public class TurretIOTalonFX implements TurretIO {
  private static final boolean CRT = SENSOR_MODE == SensorMode.DUAL_CANCODER_CRT;

  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
  protected final CANcoder encoderA = new CANcoder(ENCODER_A_ID, BUS);
  /** Null in single-CANcoder mode. */
  protected final CANcoder encoderB = CRT ? new CANcoder(ENCODER_B_ID, BUS) : null;

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {
    SETPOINT_DEADBAND.in(Rotations), FEEDFORWARD_DEADBAND.in(Volts)
  };

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();
  private final StatusSignal<Angle> absoluteA = encoderA.getAbsolutePosition();
  private final StatusSignal<Angle> absoluteB = CRT ? encoderB.getAbsolutePosition() : null;
  private final List<BaseStatusSignal> signals = new ArrayList<>();

  private boolean seeded = !CRT;

  public TurretIOTalonFX() {
    configureEncoder(encoderA, ENCODER_A_OFFSET, ENCODER_A_CLOCKWISE_POSITIVE);
    if (CRT) {
      configureEncoder(encoderB, ENCODER_B_OFFSET, ENCODER_B_CLOCKWISE_POSITIVE);
    }

    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    if (CRT) {
      config.Feedback.SensorToMechanismRatio = GEAR_RATIO;
    } else {
      config.Feedback.FeedbackRemoteSensorID = ENCODER_A_ID;
      config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
      config.Feedback.RotorToSensorRatio = GEAR_RATIO;
      config.Feedback.SensorToMechanismRatio = 1.0;
    }
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ANGLE.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ANGLE.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);

    signals.addAll(
        List.of(position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature, absoluteA));
    if (CRT) {
      signals.add(absoluteB);
    }
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature, absoluteA);
    if (CRT) {
      BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, absoluteB);
      ParentDevice.optimizeBusUtilizationForAll(motor, encoderA, encoderB);
    } else {
      // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
      BaseStatusSignal.setUpdateFrequencyForAll(
          FAST_SIGNAL_RATE, encoderA.getPosition(), encoderA.getVelocity());
      ParentDevice.optimizeBusUtilizationForAll(motor, encoderA);
    }
  }

  private static void configureEncoder(CANcoder encoder, Angle offset, boolean clockwisePositive) {
    var config = new CANcoderConfiguration();
    config.MagnetSensor.MagnetOffset = offset.in(Rotations);
    config.MagnetSensor.SensorDirection =
        clockwisePositive
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, config);
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    BaseStatusSignal.refreshAll(signals);
    inputs.motorConnected = motor.isConnected();
    inputs.encoderAConnected = encoderA.isConnected();
    inputs.encoderBConnected = !CRT || encoderB.isConnected();
    // Reported before seeding so the position read this loop is never mistaken for absolute.
    inputs.seeded = seeded;
    inputs.position = position.getValue();
    inputs.velocity = velocity.getValue();
    inputs.encoderAAbsolute = absoluteA.getValue();
    inputs.encoderBAbsolute = CRT ? absoluteB.getValue() : Rotations.zero();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();

    if (!seeded) {
      trySeed();
    }
  }

  private void trySeed() {
    if (!BaseStatusSignal.isAllGood(absoluteA, absoluteB)) {
      return;
    }
    CrtSolver.solve(CRT_CONFIG, absoluteA.getValue(), absoluteB.getValue())
        .ifPresent(
            angle -> {
              motor.setPosition(angle);
              seeded = true;
            });
  }

  @Override
  public void setPosition(Angle angle, Voltage feedforward) {
    double rotations = angle.in(Rotations);
    double volts = feedforward.in(Volts);
    sender.sendIfMoved(
        positionRequest.withPosition(rotations).withFeedForward(volts),
        positionDeadbands,
        rotations,
        volts);
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public void reseed() {
    if (CRT) {
      seeded = false;
    }
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
```

File: `src/main/java/frc/robot/subsystems/turret/TurretIOSim.java`
```java
package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/** Simulated turret: real TalonFX IO plus a DCMotorSim, with CANcoders for the selected mode. */
public class TurretIOSim extends TurretIOTalonFX {
  private final DCMotorSim physics =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(
              SIM_MOTOR, SIM_MOI.in(KilogramSquareMeters), GEAR_RATIO),
          SIM_MOTOR);
  private final TalonFXSimState motorSim = motor.getSimState();
  private final CANcoderSimState encoderASim = encoderA.getSimState();
  private final CANcoderSimState encoderBSim = encoderB != null ? encoderB.getSimState() : null;

  public TurretIOSim() {
    physics.setState(SIM_STARTING_ANGLE.in(Radians), 0.0);
    motorSim.Orientation =
        MOTOR_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
    encoderASim.Orientation =
        ENCODER_A_CLOCKWISE_POSITIVE
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    if (encoderBSim != null) {
      encoderBSim.Orientation =
          ENCODER_B_CLOCKWISE_POSITIVE
              ? ChassisReference.Clockwise_Positive
              : ChassisReference.CounterClockwise_Positive;
    }
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderASim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double turretRotations = Radians.of(physics.getAngularPosition()).in(Rotations);
    double turretRps = RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(turretRotations * GEAR_RATIO);
    motorSim.setRotorVelocity(turretRps * GEAR_RATIO);

    if (encoderBSim == null) {
      encoderASim.setRawPosition(turretRotations - ENCODER_A_OFFSET.in(Rotations));
      encoderASim.setVelocity(turretRps);
    } else {
      double ratioA = (double) DRIVE_GEAR_TEETH / ENCODER_A_TEETH;
      double ratioB = (double) DRIVE_GEAR_TEETH / ENCODER_B_TEETH;
      encoderBSim.setSupplyVoltage(battery);
      encoderASim.setRawPosition(turretRotations * ratioA - ENCODER_A_OFFSET.in(Rotations));
      encoderASim.setVelocity(turretRps * ratioA);
      encoderBSim.setRawPosition(turretRotations * ratioB - ENCODER_B_OFFSET.in(Rotations));
      encoderBSim.setVelocity(turretRps * ratioB);
    }

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/turret/Turret.java`
```java
package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style turret driven by its own state machine.
 *
 * <p>While tracking, the robot-relative target is wrapped to the equivalent angle inside the
 * travel limits closest to the current position, and robot yaw rate is fed forward so the turret
 * counter-rotates as the robot turns.
 *
 * <ul>
 *   <li>{@code DISABLED}: robot disabled; motor neutral.
 *   <li>{@code FAULT}: a device is disconnected or the absolute angle is unresolved.
 *   <li>{@code MOVING} / {@code AT_GOAL}: Motion Magic to the wrapped target.
 *   <li>{@code JAMMED}: stalled while moving or a fixed move timed out.
 *   <li>{@code SYSID}: a SysId test is driving the motor.
 * </ul>
 */
public class Turret implements Mechanism {
  public enum Goal {
    CENTER(Degrees.of(0.0)),
    /** Follow the robot-relative target from {@link #setTrackingSupplier}. */
    TRACKING(null);

    private final Angle angle;

    Goal(Angle angle) {
      this.angle = angle;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    MOVING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  /** A wrapped turret target and whether the requested direction is inside the travel limits. */
  public record WrapResult(Angle angle, boolean reachable) {}

  private final TurretIO io;
  private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
  private final SysIdRoutine sysIdRoutine;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector jamDetector = new StallDetector(JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert("turret-disconnected", "Turret motor or CANcoder disconnected.", Alert.Level.HIGH);
  private final Alert unseededAlert =
      new Alert(
          "turret-unseeded",
          "Turret absolute angle unresolved: CRT encoders disagree. Check offsets, then reseed.",
          Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert("turret-jammed", "Turret jammed. Set a new goal to retry.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.CENTER;
  private Supplier<Rotation2d> trackingTarget = () -> Rotation2d.ZERO;
  private Supplier<AngularVelocity> robotYawRate = () -> RadiansPerSecond.zero();
  private Angle heldAngle = null;
  private boolean jammed = false;
  private boolean sysIdActive = false;
  private boolean atGoal = false;

  public Turret(TurretIO io) {
    this.io = io;
    sysIdRoutine =
        new SysIdRoutine(
            "Turret", this, this::runSysIdVoltage, this::endSysId, this::atSysIdLimit, SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  /**
   * Of all angles equivalent to {@code target} (target + k turns), picks the one inside [min, max]
   * closest to {@code current}. If none is inside, returns the equivalent nearest the middle of
   * the range clamped to the limits, marked unreachable.
   */
  public static WrapResult wrap(Rotation2d target, Angle current, Angle min, Angle max) {
    double t = target.getRotations();
    double now = current.in(Rotations);
    double lo = min.in(Rotations);
    double hi = max.in(Rotations);

    double best = Double.NaN;
    for (int k = (int) Math.floor(lo - t) - 1; k <= (int) Math.ceil(hi - t) + 1; k++) {
      double candidate = t + k;
      if (candidate < lo || candidate > hi) {
        continue;
      }
      if (Double.isNaN(best) || Math.abs(candidate - now) < Math.abs(best - now)) {
        best = candidate;
      }
    }
    if (!Double.isNaN(best)) {
      return new WrapResult(Rotations.of(best), true);
    }
    double nearestMiddle = t + Math.round((lo + hi) / 2.0 - t);
    return new WrapResult(Rotations.of(Math.clamp(nearestMiddle, lo, hi)), false);
  }

  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldAngle != null) {
      goal = newGoal;
      heldAngle = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /**
   * @param robotRelativeTarget direction to aim, relative to robot forward
   * @param yawRate robot angular velocity (counter-clockwise positive), fed forward while tracking
   */
  public void setTrackingSupplier(
      Supplier<Rotation2d> robotRelativeTarget, Supplier<AngularVelocity> yawRate) {
    trackingTarget = robotRelativeTarget;
    robotYawRate = yawRate;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public Angle getAngle() {
    return inputs.position;
  }

  public SysIdRoutine getSysIdRoutine() {
    return sysIdRoutine;
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("Turret GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("Turret Hold " + target);
  }

  /** Re-solves the absolute angle (CRT mode) and finishes once seeded. */
  public Command reseed() {
    return run(coroutine -> {
          io.reseed();
          coroutine.yield();
          coroutine.waitUntil(() -> inputs.seeded);
        })
        .named("Turret Reseed");
  }

  public Command sysIdAll() {
    return sysIdRoutine.all();
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Turret", inputs);

    WrapResult target = target();
    updateDetectors();
    State next = nextState(target);
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput(target);

    boolean connected =
        inputs.motorConnected && inputs.encoderAConnected && inputs.encoderBConnected;
    disconnectedAlert.set(!connected);
    unseededAlert.set(connected && !inputs.seeded);
    jammedAlert.set(state == State.JAMMED);
    Logger.recordOutput("Turret/State", state);
    Logger.recordOutput("Turret/Goal", goal);
    Logger.recordOutputMeasure("Turret/TargetAngle", target.angle());
    Logger.recordOutput("Turret/TargetUnreachable", !target.reachable());
    Logger.recordOutput("Turret/AtGoal", atGoal);
    Logger.recordOutput("Turret/ControlSends", io.getControlSends());
  }

  private void updateDetectors() {
    if (state == State.MOVING) {
      boolean barelyMoving =
          inputs.velocity.abs(RadiansPerSecond) < STALL_VELOCITY.in(RadiansPerSecond);
      boolean stalled = jamDetector.update(inputs.statorCurrent, barelyMoving);
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (stalled || timedOut) {
        jammed = true;
      }
    } else {
      jamDetector.reset();
    }
  }

  private State nextState(WrapResult target) {
    if (!inputs.motorConnected
        || !inputs.encoderAConnected
        || !inputs.encoderBConnected
        || !inputs.seeded) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdActive) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    boolean inTolerance = inputs.position.isNear(target.angle(), TOLERANCE);
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : State.MOVING;
  }

  private void applyOutput(WrapResult target) {
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case MOVING, AT_GOAL -> io.setPosition(target.angle(), feedforward());
      case SYSID -> {
        // The SysId command drives the motor.
      }
    }
  }

  private WrapResult target() {
    if (heldAngle != null) {
      return new WrapResult(heldAngle, true);
    }
    if (goal == Goal.TRACKING) {
      return wrap(trackingTarget.get(), inputs.position, MIN_ANGLE, MAX_ANGLE);
    }
    double clamped =
        Math.clamp(goal.angle.in(Radians), MIN_ANGLE.in(Radians), MAX_ANGLE.in(Radians));
    return new WrapResult(Radians.of(clamped), true);
  }

  /** Counter-rotates against robot yaw while tracking. */
  private Voltage feedforward() {
    if (goal != Goal.TRACKING || heldAngle != null) {
      return Volts.zero();
    }
    return Volts.of(-KV * robotYawRate.get().in(RotationsPerSecond));
  }

  private void runSysIdVoltage(Voltage voltage) {
    sysIdActive = true;
    io.setVoltage(voltage);
  }

  private void endSysId() {
    sysIdActive = false;
    heldAngle = inputs.position;
  }

  private boolean atSysIdLimit(Direction direction) {
    if (!inputs.seeded) {
      return true;
    }
    double radians = inputs.position.in(Radians);
    double margin = SYSID_LIMIT_MARGIN.in(Radians);
    return direction == Direction.FORWARD
        ? radians >= MAX_ANGLE.in(Radians) - margin
        : radians <= MIN_ANGLE.in(Radians) + margin;
  }
}
```

- [ ] **Step 2: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 3: Commit**

```bash
git add src/main/java/frc/robot/subsystems/turret
git commit -m "feat(turret): add 2026 REBUILT turret with dual-CANcoder CRT or single-CANcoder modes"
```

---
### Task 10: Superstructure, OpModes, Robot wiring, and sim verification

**Files:**
- Create: `src/main/java/frc/robot/superstructure/Superstructure.java`
- Create: `src/main/java/frc/robot/opmodes/sysid/SysIdOpMode.java` and one concrete SysId OpMode per routine (11 files, listed in Step 4)
- Replace: `src/main/java/frc/robot/Robot.java`, `src/main/java/frc/robot/opmodes/DefaultTeleopOpMode.java`, `src/main/java/frc/robot/opmodes/DefaultAutoOpMode.java`

**Interfaces:**
- Consumes: every mechanism from Tasks 3–9.
- Produces: `Superstructure.DesiredState {IDLE, INTAKE, SHOOT, OUTTAKE}`, `Superstructure.State {IDLING, INTAKING, SHOOTING_SPINUP, SHOOTING_FEED, OUTTAKING}`, `setDesiredState`, `getDesiredState`, `getState`, `isReadyToShoot`, `Command request(DesiredState)`; public `Robot` fields `elevator, arm, doubleArm, intakePivot, rotatingIntakeRollers, intakeExtension, extensionIntakeRollers, flywheel, hood, turret, superstructure`.

- [ ] **Step 1: Write the superstructure**

File: `src/main/java/frc/robot/superstructure/Superstructure.java`
```java
package frc.robot.superstructure;

import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeRollers;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooter.ShotMap;
import frc.robot.subsystems.turret.Turret;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/**
 * 2026 REBUILT superstructure, same DesiredState → State pattern as 2064's 2026 code.
 *
 * <p>Differences from 2026: mechanism goals are set only when the state changes (the mechanisms
 * hold them and only talk to their motors when something changes), readiness comes from the
 * mechanisms' own state machines, and feeding stays latched while the driver holds SHOOT so a
 * flywheel dip after each shot does not stutter the feed.
 */
public class Superstructure implements Mechanism {
  public enum DesiredState {
    IDLE,
    INTAKE,
    SHOOT,
    OUTTAKE
  }

  public enum State {
    IDLING,
    INTAKING,
    SHOOTING_SPINUP,
    SHOOTING_FEED,
    OUTTAKING
  }

  private final IntakeExtension extension;
  private final IntakeRollers rollers;
  private final Flywheel flywheel;
  private final Hood hood;
  private final Turret turret;

  private DesiredState desiredState = DesiredState.IDLE;
  private State state = null;

  /**
   * @param targetDistance distance from the shooter to the target (from pose estimation)
   * @param targetDirection robot-relative direction to the target
   * @param robotYawRate robot angular velocity, counter-clockwise positive
   */
  public Superstructure(
      IntakeExtension extension,
      IntakeRollers rollers,
      Flywheel flywheel,
      Hood hood,
      Turret turret,
      Supplier<Distance> targetDistance,
      Supplier<Rotation2d> targetDirection,
      Supplier<AngularVelocity> robotYawRate) {
    this.extension = extension;
    this.rollers = rollers;
    this.flywheel = flywheel;
    this.hood = hood;
    this.turret = turret;

    ShotMap shotMap = ShooterConstants.SHOT_MAP;
    flywheel.setTrackingSupplier(() -> shotMap.get(targetDistance.get()).flywheelSpeed());
    hood.setTrackingSupplier(() -> shotMap.get(targetDistance.get()).hoodAngle());
    turret.setTrackingSupplier(targetDirection, robotYawRate);
    // The turret always tracks the target, like the 2026 AUTO turret mode.
    turret.setGoal(Turret.Goal.TRACKING);

    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setDesiredState(DesiredState desired) {
    desiredState = desired;
  }

  public DesiredState getDesiredState() {
    return desiredState;
  }

  public State getState() {
    return state;
  }

  public boolean isReadyToShoot() {
    return flywheel.atSpeed() && hood.atGoal() && turret.atGoal();
  }

  /** Requests a state while the command runs, then returns to IDLE. */
  public Command request(DesiredState desired) {
    return run(coroutine -> {
          setDesiredState(desired);
          coroutine.park();
        })
        .whenExited(() -> setDesiredState(DesiredState.IDLE))
        .named("Superstructure " + desired);
  }

  private void periodic() {
    State next =
        switch (desiredState) {
          case IDLE -> State.IDLING;
          case INTAKE -> State.INTAKING;
          case OUTTAKE -> State.OUTTAKING;
          case SHOOT ->
              state == State.SHOOTING_FEED || isReadyToShoot()
                  ? State.SHOOTING_FEED
                  : State.SHOOTING_SPINUP;
        };
    if (next != state) {
      enter(next);
      state = next;
    }

    Logger.recordOutput("Superstructure/DesiredState", desiredState);
    Logger.recordOutput("Superstructure/State", state);
    Logger.recordOutput("Superstructure/ReadyToShoot", isReadyToShoot());
  }

  /** Sets every mechanism's goal for a state. Runs once per transition. */
  private void enter(State next) {
    switch (next) {
      case IDLING -> {
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.IDLE);
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
      }
      case INTAKING -> {
        extension.setGoal(IntakeExtension.Goal.INTAKE);
        rollers.setGoal(IntakeRollers.Goal.INTAKE);
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
      }
      case OUTTAKING -> {
        extension.setGoal(IntakeExtension.Goal.INTAKE);
        rollers.setGoal(IntakeRollers.Goal.EJECT);
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
      }
      case SHOOTING_SPINUP -> {
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.IDLE);
        flywheel.setGoal(Flywheel.Goal.TRACKING);
        hood.setGoal(Hood.Goal.TRACKING);
      }
      case SHOOTING_FEED -> {
        // No indexer snippet: the intake rollers stand in for the 2026 indexer/kicker feed.
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.INTAKE);
        flywheel.setGoal(Flywheel.Goal.TRACKING);
        hood.setGoal(Hood.Goal.TRACKING);
      }
    }
  }
}
```

- [ ] **Step 2: Wire every mechanism into `Robot`**

File: `src/main/java/frc/robot/Robot.java`
```java
package frc.robot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RadiansPerSecond;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.doublearm.DoubleArm;
import frc.robot.subsystems.doublearm.DoubleArmIO;
import frc.robot.subsystems.doublearm.DoubleArmIOSim;
import frc.robot.subsystems.doublearm.DoubleArmIOTalonFX;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeExtensionIO;
import frc.robot.subsystems.extensionintake.IntakeExtensionIOSim;
import frc.robot.subsystems.extensionintake.IntakeExtensionIOTalonFX;
import frc.robot.subsystems.rotatingintake.IntakePivot;
import frc.robot.subsystems.rotatingintake.IntakePivotIO;
import frc.robot.subsystems.rotatingintake.IntakePivotIOSim;
import frc.robot.subsystems.rotatingintake.IntakePivotIOTalonFX;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.FlywheelIO;
import frc.robot.subsystems.shooter.FlywheelIOSim;
import frc.robot.subsystems.shooter.FlywheelIOTalonFX;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.HoodIO;
import frc.robot.subsystems.shooter.HoodIOSim;
import frc.robot.subsystems.shooter.HoodIOTalonFX;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.superstructure.Superstructure;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Robot entry point. Starts AdvantageKit logging, builds every mechanism with the IO for the
 * current mode, and runs the Commands v3 scheduler.
 *
 * <p>This snippet robot carries every example mechanism at once (unique CAN IDs) so they can all be
 * exercised in simulation. A season robot copies only the packages it needs. OpModes in {@code
 * frc.robot.opmodes} (and subpackages) are discovered from their annotations and receive this
 * instance in their constructor.
 */
public class Robot extends LoggedOpModeRobot {
  public final Elevator elevator;
  public final Arm arm;
  public final DoubleArm doubleArm;
  public final IntakePivot intakePivot;
  public final frc.robot.subsystems.rotatingintake.IntakeRollers rotatingIntakeRollers;
  public final IntakeExtension intakeExtension;
  public final frc.robot.subsystems.extensionintake.IntakeRollers extensionIntakeRollers;
  public final Flywheel flywheel;
  public final Hood hood;
  public final Turret turret;
  public final Superstructure superstructure;

  public Robot() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    switch (Constants.CURRENT_MODE) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }
    Logger.start();

    var mode = Constants.CURRENT_MODE;
    elevator =
        new Elevator(
            switch (mode) {
              case REAL -> new ElevatorIOTalonFX();
              case SIM -> new ElevatorIOSim();
              case REPLAY -> new ElevatorIO() {};
            });
    arm =
        new Arm(
            switch (mode) {
              case REAL -> new ArmIOTalonFX();
              case SIM -> new ArmIOSim();
              case REPLAY -> new ArmIO() {};
            });
    doubleArm =
        new DoubleArm(
            switch (mode) {
              case REAL -> new DoubleArmIOTalonFX();
              case SIM -> new DoubleArmIOSim();
              case REPLAY -> new DoubleArmIO() {};
            });
    intakePivot =
        new IntakePivot(
            switch (mode) {
              case REAL -> new IntakePivotIOTalonFX();
              case SIM -> new IntakePivotIOSim();
              case REPLAY -> new IntakePivotIO() {};
            });
    rotatingIntakeRollers =
        new frc.robot.subsystems.rotatingintake.IntakeRollers(
            switch (mode) {
              case REAL -> new frc.robot.subsystems.rotatingintake.IntakeRollersIOTalonFX();
              case SIM -> new frc.robot.subsystems.rotatingintake.IntakeRollersIOSim();
              case REPLAY -> new frc.robot.subsystems.rotatingintake.IntakeRollersIO() {};
            });
    intakeExtension =
        new IntakeExtension(
            switch (mode) {
              case REAL -> new IntakeExtensionIOTalonFX();
              case SIM -> new IntakeExtensionIOSim();
              case REPLAY -> new IntakeExtensionIO() {};
            });
    extensionIntakeRollers =
        new frc.robot.subsystems.extensionintake.IntakeRollers(
            switch (mode) {
              case REAL -> new frc.robot.subsystems.extensionintake.IntakeRollersIOTalonFX();
              case SIM -> new frc.robot.subsystems.extensionintake.IntakeRollersIOSim();
              case REPLAY -> new frc.robot.subsystems.extensionintake.IntakeRollersIO() {};
            });
    flywheel =
        new Flywheel(
            switch (mode) {
              case REAL -> new FlywheelIOTalonFX();
              case SIM -> new FlywheelIOSim();
              case REPLAY -> new FlywheelIO() {};
            });
    hood =
        new Hood(
            switch (mode) {
              case REAL -> new HoodIOTalonFX();
              case SIM -> new HoodIOSim();
              case REPLAY -> new HoodIO() {};
            });
    turret =
        new Turret(
            switch (mode) {
              case REAL -> new TurretIOTalonFX();
              case SIM -> new TurretIOSim();
              case REPLAY -> new TurretIO() {};
            });

    // Placeholder targeting: replace with the drivetrain pose estimate and target position.
    superstructure =
        new Superstructure(
            intakeExtension,
            extensionIntakeRollers,
            flywheel,
            hood,
            turret,
            () -> Meters.of(3.0),
            () -> Rotation2d.fromDegrees(45.0),
            () -> RadiansPerSecond.zero());
  }

  @Override
  public void robotPeriodic() {
    // Runs mechanism periodic callbacks, polls triggers, and resumes command coroutines.
    Scheduler.getDefault().run();
  }
}
```

- [ ] **Step 3: Replace the default OpModes**

File: `src/main/java/frc/robot/opmodes/DefaultTeleopOpMode.java`
```java
package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.doublearm.DoubleArm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.rotatingintake.IntakePivot;
import frc.robot.subsystems.rotatingintake.IntakeRollers;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Example teleop bindings for every snippet. Bindings only request goals; the mechanisms' state
 * machines do the rest.
 *
 * <ul>
 *   <li>Driver (port 0): 2026 superstructure — right trigger intake, right bumper shoot, left
 *       bumper outtake (all while held).
 *   <li>Operator (port 1): 2025 elevator on A/B/X/Y (L1–L4) and the D-pad (barge, stow, algae);
 *       2024 arm on the bumpers (hold amp / subwoofer); 2024 ground intake on the right trigger;
 *       2023 double arm on the left trigger (hold high cone).
 * </ul>
 */
@Teleop(name = "Default Teleop", group = "Competition")
public class DefaultTeleopOpMode extends PeriodicOpMode {
  private final CommandXboxController driver = new CommandXboxController(0);
  private final CommandXboxController operator = new CommandXboxController(1);

  public DefaultTeleopOpMode(Robot robot) {
    driver.rightTrigger().whileTrue(robot.superstructure.request(DesiredState.INTAKE));
    driver.rightBumper().whileTrue(robot.superstructure.request(DesiredState.SHOOT));
    driver.leftBumper().whileTrue(robot.superstructure.request(DesiredState.OUTTAKE));

    operator.a().onTrue(robot.elevator.goTo(Elevator.Goal.L1));
    operator.b().onTrue(robot.elevator.goTo(Elevator.Goal.L2));
    operator.x().onTrue(robot.elevator.goTo(Elevator.Goal.L3));
    operator.y().onTrue(robot.elevator.goTo(Elevator.Goal.L4));
    operator.dpadUp().onTrue(robot.elevator.goTo(Elevator.Goal.BARGE));
    operator.dpadDown().onTrue(robot.elevator.goTo(Elevator.Goal.STOW));
    operator.dpadLeft().onTrue(robot.elevator.goTo(Elevator.Goal.LOWER_ALGAE));
    operator.dpadRight().onTrue(robot.elevator.goTo(Elevator.Goal.UPPER_ALGAE));

    operator.leftBumper().whileTrue(robot.arm.hold(Arm.Goal.AMP));
    operator.rightBumper().whileTrue(robot.arm.hold(Arm.Goal.SUBWOOFER));

    operator
        .rightTrigger()
        .whileTrue(
            Command.parallel(
                    robot.intakePivot.hold(IntakePivot.Goal.DEPLOYED),
                    robot.rotatingIntakeRollers.hold(IntakeRollers.Goal.INTAKE))
                .named("Ground Intake"));

    operator.leftTrigger().whileTrue(robot.doubleArm.hold(DoubleArm.Goal.HIGH_CONE));
  }
}
```

File: `src/main/java/frc/robot/opmodes/DefaultAutoOpMode.java`
```java
package frc.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/** Example autonomous: intake for two seconds, then shoot for three. */
@Autonomous(name = "Default Auto", group = "Autonomous")
public class DefaultAutoOpMode extends PeriodicOpMode {
  private final Command routine;

  public DefaultAutoOpMode(Robot robot) {
    routine =
        Command.sequence(
                robot.superstructure.request(DesiredState.INTAKE).withTimeout(Seconds.of(2.0)),
                robot.superstructure.request(DesiredState.SHOOT).withTimeout(Seconds.of(3.0)))
            .named("Example Auto: Intake Then Shoot");
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(routine);
  }
}
```

- [ ] **Step 4: Add SysId utility OpModes** (select in the Driver Station's Utility mode; A/B = quasistatic forward/reverse, X/Y = dynamic forward/reverse, each while held; right bumper = run all four)

File: `src/main/java/frc/robot/opmodes/sysid/SysIdOpMode.java`
```java
package frc.robot.opmodes.sysid;

import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Base for SysId utility OpModes. Controller port 0: A/B quasistatic forward/reverse, X/Y dynamic
 * forward/reverse (while held), right bumper runs all four tests.
 */
public abstract class SysIdOpMode extends PeriodicOpMode {
  private final CommandXboxController controller = new CommandXboxController(0);

  protected SysIdOpMode(SysIdRoutine routine) {
    controller.a().whileTrue(routine.quasistatic(Direction.FORWARD));
    controller.b().whileTrue(routine.quasistatic(Direction.REVERSE));
    controller.x().whileTrue(routine.dynamic(Direction.FORWARD));
    controller.y().whileTrue(routine.dynamic(Direction.REVERSE));
    controller.rightBumper().onTrue(routine.all());
  }
}
```

Create each of these 11 files with exactly this shape (`<Class>`, `<Name>`, `<routine>` from the table):

```java
package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

@Utility(name = "SysId: <Name>", group = "SysId")
public class <Class> extends SysIdOpMode {
  public <Class>(Robot robot) {
    super(<routine>);
  }
}
```

| File / `<Class>` | `<Name>` | `<routine>` |
|---|---|---|
| `ElevatorSysIdOpMode` | `Elevator` | `robot.elevator.getSysIdRoutine()` |
| `ArmSysIdOpMode` | `Arm` | `robot.arm.getSysIdRoutine()` |
| `DoubleArmShoulderSysIdOpMode` | `Double Arm Shoulder` | `robot.doubleArm.getShoulderSysIdRoutine()` |
| `DoubleArmElbowSysIdOpMode` | `Double Arm Elbow` | `robot.doubleArm.getElbowSysIdRoutine()` |
| `IntakePivotSysIdOpMode` | `Intake Pivot` | `robot.intakePivot.getSysIdRoutine()` |
| `RotatingIntakeRollersSysIdOpMode` | `Rotating Intake Rollers` | `robot.rotatingIntakeRollers.getSysIdRoutine()` |
| `IntakeExtensionSysIdOpMode` | `Intake Extension` | `robot.intakeExtension.getSysIdRoutine()` |
| `ExtensionIntakeRollersSysIdOpMode` | `Extension Intake Rollers` | `robot.extensionIntakeRollers.getSysIdRoutine()` |
| `FlywheelSysIdOpMode` | `Flywheel` | `robot.flywheel.getSysIdRoutine()` |
| `HoodSysIdOpMode` | `Hood` | `robot.hood.getSysIdRoutine()` |
| `TurretSysIdOpMode` | `Turret` | `robot.turret.getSysIdRoutine()` |

Generate them with:

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets/src/main/java/frc/robot/opmodes/sysid
while IFS='|' read -r cls name routine; do
cat > "$cls.java" <<EOF
package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for $name. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: $name", group = "SysId")
public class $cls extends SysIdOpMode {
  public $cls(Robot robot) {
    super($routine);
  }
}
EOF
done <<'TABLE'
ElevatorSysIdOpMode|Elevator|robot.elevator.getSysIdRoutine()
ArmSysIdOpMode|Arm|robot.arm.getSysIdRoutine()
DoubleArmShoulderSysIdOpMode|Double Arm Shoulder|robot.doubleArm.getShoulderSysIdRoutine()
DoubleArmElbowSysIdOpMode|Double Arm Elbow|robot.doubleArm.getElbowSysIdRoutine()
IntakePivotSysIdOpMode|Intake Pivot|robot.intakePivot.getSysIdRoutine()
RotatingIntakeRollersSysIdOpMode|Rotating Intake Rollers|robot.rotatingIntakeRollers.getSysIdRoutine()
IntakeExtensionSysIdOpMode|Intake Extension|robot.intakeExtension.getSysIdRoutine()
ExtensionIntakeRollersSysIdOpMode|Extension Intake Rollers|robot.extensionIntakeRollers.getSysIdRoutine()
FlywheelSysIdOpMode|Flywheel|robot.flywheel.getSysIdRoutine()
HoodSysIdOpMode|Hood|robot.hood.getSysIdRoutine()
TurretSysIdOpMode|Turret|robot.turret.getSysIdRoutine()
TABLE
ls
```

- [ ] **Step 5: Build** — run the build command. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 6: Commit**

```bash
git add -A
git commit -m "feat: add 2026 superstructure, example OpModes, SysId utility OpModes, and wire all snippets into Robot"
```

- [ ] **Step 7: Headless sim smoke run (disabled)**

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets
export JAVA_HOME=/tmp/claude-1000/-home-levi-repos-robotics-Subsystem-Snippets/ff5d6909-53c9-4487-b7d4-72f2b59745cc/scratchpad/jdk
timeout 40 ./gradlew run --console=plain > /tmp/claude-1000/-home-levi-repos-robotics-Subsystem-Snippets/ff5d6909-53c9-4487-b7d4-72f2b59745cc/scratchpad/sim-disabled.log 2>&1; \
grep -iE "exception|error|Robot program starting|Unhandled" /tmp/claude-1000/-home-levi-repos-robotics-Subsystem-Snippets/ff5d6909-53c9-4487-b7d4-72f2b59745cc/scratchpad/sim-disabled.log | head -40
```

Expected: robot program starts; no exceptions or stack traces (CTRE sim warnings about missing hardware are acceptable; note anything else).

- [ ] **Step 8: Enabled sim check (temporary patch, never committed)**

Add to `Robot` temporarily:

```java
  private int simLoops = 0;

  @Override
  public void simulationPeriodic() {
    simLoops++;
    if (simLoops == 50) {
      org.wpilib.simulation.DriverStationSim.setRobotMode(
          org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
      org.wpilib.simulation.DriverStationSim.setEnabled(true);
      org.wpilib.simulation.DriverStationSim.notifyNewData();
    }
    if (simLoops == 300 || simLoops == 900) {
      System.out.printf(
          "[SIMCHECK %d] elevator=%s/%s arm=%s doubleArm=%s pivot=%s ext=%s flywheel=%s hood=%s turret=%s super=%s%n",
          simLoops,
          elevator.getState(),
          elevator.getHeight(),
          arm.getState(),
          doubleArm.getState(),
          intakePivot.getState(),
          intakeExtension.getState(),
          flywheel.getState(),
          hood.getState(),
          turret.getState(),
          superstructure.getState());
    }
    if (simLoops == 320) {
      elevator.setGoal(Elevator.Goal.L4);
      arm.setGoal(Arm.Goal.AMP);
      doubleArm.setGoal(DoubleArm.Goal.HIGH_CONE);
      intakePivot.setGoal(IntakePivot.Goal.DEPLOYED);
      superstructure.setDesiredState(Superstructure.DesiredState.SHOOT);
    }
  }
```

Run `timeout 45 ./gradlew run` and grep `SIMCHECK`. Expected at loop 300: elevator and intake extension finished HOMING (AT_GOAL), arm/double arm/pivot/hood/turret AT_GOAL, flywheel IDLE, superstructure IDLING. Expected at loop 900: elevator AT_GOAL at ~60 in, arm/double arm/pivot AT_GOAL, flywheel AT_SPEED or RECOVERING, superstructure SHOOTING_FEED. Anything in FAULT/JAMMED or stuck in HOMING is a bug: debug it (superpowers:systematic-debugging), fix in the relevant task's files, and rebuild. Then remove the patch:

```bash
git checkout src/main/java/frc/robot/Robot.java
git status --short   # expect clean
```

If a fix was needed, commit it with a message describing the bug.

---

## Self-review notes

- Spec coverage: platform/build (Task 1); lib incl. ControlSender send-on-change, SysId v3 port, CRT (Task 2); elevator 2025 (3); arm 2024 (4); double arm 2023 with IK + coupled FF + 2-link sim (5); rotating intake with PivotType + own rollers (6); extension intake 2026 with homing + own rollers (7); shooter flywheel/hood/shot map (8); turret with both sensor modes and wrap solver (9); superstructure, OpModes, SysId OpModes, verification (10). No new tests, per spec.
- Rollers goals follow the spec (`IDLE, INTAKE, EJECT, HOLD`); the spec's `HAS_PIECE` state name is kept.
- Risks carried from the spec: alpha API names may differ from this plan in small ways (fix at the build step of the task that hits them and note in the commit); Phoenix background re-send is relied on for send-on-change.
