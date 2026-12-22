# Subsystem Snippets

Read [CODING_STANDARDS.md](CODING_STANDARDS.md) before changing a snippet. Use [elevatorSubsystem](src/main/java/frc/robot/subsystems/elevatorSubsystem) and [Elevator Demo](src/main/java/frc/robot/opmodes/ElevatorDemoTeleopOpMode.java) as the reference.

- Students know Java and are learning FRC. Keep examples easy to copy separately. Leave mechanism logic in the package even when another example does something similar.
- Keep the 2027 WPILib, Commands v3, AdvantageKit and Phoenix setup. Use 2026 competition code as a style reference only. Never introduce YAMS.
- Preserve hardware, sim and replay IO. Keep bindings on the mechanism and button choices in the OpMode. Keep one reusable SysId OpMode.
- Use belt-driven elevator examples. Team 2064 used a pivot arm for L1 through L3 in 2025. Both REEFSCAPE elevators here are hypothetical.
- Write brief class and method comments in the team's voice. Explain robot behavior, control decisions and real game examples. Check historical details before attributing them to a team robot.
- Keep setup instructions, copy dependencies and demo controls in the root README. Skip per-subsystem READMEs and new test suites unless requested.
- Use Java 25 and the Gradle wrapper. The build applies Spotless. Check the resulting diff and exercise changed behavior in sim when possible. Keep changes scoped to the requested examples.
