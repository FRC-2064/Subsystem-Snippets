package frc.robot;

import org.wpilib.framework.RobotBase;

/** WPILib starts the robot here. Create the mechanisms in Robot after the logger starts. */
public final class Main {
    private Main() {}

    /** Main initialization function. Do not perform any initialization here. */
    public static void main(String... args) {
        RobotBase.startRobot(Robot::new);
    }
}
