# Writing a subsystem for 2064

If we decide to put an elevator on the robot, we should be able to grab the [elevator package](src/main/java/frc/robot/subsystems/elevatorSubsystem) without having to grab the pivoting elevator too. Some of the code will look pretty similar between the two. That's fine.

## What goes where

- Use a package like `elevatorSubsystem` or `shooterSubsystem`. Keep the mechanism, constants, IO interface, hardware and simulation together. Document any shared dependencies in the [README](README.md).
- Give the subsystem a `create(mode)` method. Use the hardware IO on the robot, the sim IO in simulation and an empty IO in replay. Keep the constructor that takes an IO.
- Use `@AutoLog` on the inputs class. Read sensors into the generated `AutoLogged` object and call `Logger.processInputs` before making decisions. In replay, that's where we get the measurements from the log. Use `@AutoLogOutput` for fields and getters we want to graph.
- Keep WPILib units on the values as long as we can. Use feet for travel and inches for smaller dimensions. Convert to meters where a library requires them. Keep the gains, encoder conversion, motion profile and limits in the same units.
- Model elevators with a belt and pulley. Use the belt pitch and tooth count to work out travel per revolution. Account for how the stages move relative to the belt.
- Use Phoenix directly. We don't use YAMS.

## Goals and states

If I press Y right after we enable, I want to score on L4. The elevator might still be trying to find the bottom. That's the difference between a goal and a state.

Use `Goal` and `State` when the distinction helps. Simple mechanisms can just have a few methods. When we need to coordinate several mechanisms, use `DesiredState` and `State` in Superstructure.

## Buttons and commands

The OpMode picks the button. The subsystem decides what happens when we press it.

```java
elevator.bind(controller.y(), Goal.L4);
elevator.bindWhileHeld(controller.rightBumper(), Goal.CORAL_STATION);
```

Keep the command on the subsystem so we can also use `elevator.goTo(Goal.L4)` in auto. Get the command name from the enum. If we change the goal, we shouldn't have to remember to change a string next to it.

Keep a small demo alongside the combined teleop example. The [SysId OpMode](src/main/java/frc/robot/opmodes/sysid/SysIdOpMode.java) shows how to select a routine for characterization.

## Names and formatting

Use `var` when it's obvious what we're creating. If we just made a configuration, we know what `c` is a line later. If we have two of them, `leaderConfig` and `followerConfig` are probably more useful.

```java
var c = new TalonFXConfiguration();
c.Slot0.withKP(P).withKD(D);
PhoenixUtil.applyConfig(leader, c);
```

- Group constants into nested classes like `ElevatorConstants.Motors` and `ElevatorConstants.Gains`. Import them statically and use `LEADER_ID`, `P` and `D` where we need them.
- Use SysId to find the feedforward gains for the mechanism. We generally leave `I` at zero and check the feedforward before adding integral control.
- Use uppercase with underscores for constants, lower camel case for fields, locals and methods, and upper camel case for classes.
- Prefer instance methods or a factory on the class that owns the behavior. Use the vendor's `.with…` methods for configuration.
- Use four spaces. Run `./gradlew spotlessApply` to format and `./gradlew build` to compile. Keep section headings simple, like `// BINDINGS`.

## Comments

Assume the reader knows Java and is new to programming a robot. Give each class a short explanation. For a public method, mention anything that might surprise someone calling it, like when a command ends or what happens when we let go of a button.

A useful comment explains why we check the elevator's velocity when we already know how much current it's drawing. We can draw a lot of current just getting the carriage moving. If we only checked current, we could decide we were jammed every time we tried to go up.
