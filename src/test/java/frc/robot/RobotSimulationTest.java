package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import edu.wpi.first.hal.HAL;
import frc.robot.opmodes.DefaultAutoOpMode;
import frc.robot.opmodes.DefaultTeleopOpMode;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * Baseline Simulation Lifecycle Tests.
 *
 * <p>Validates that OpModes construct, initialize, and execute their lifecycles
 * without crashing in a simulated environment.
 */
public class RobotSimulationTest {

  @BeforeAll
  public static void setupHAL() {
    assert HAL.initialize(500, 0);
  }

  @Test
  @DisplayName("Verify DefaultTeleopOpMode constructs and initializes cleanly")
  public void testTeleopOpModeConstruct() {
    assertDoesNotThrow(() -> {
      DefaultTeleopOpMode opMode = new DefaultTeleopOpMode();
      assertNotNull(opMode);
      opMode.start();
      opMode.periodic();
      opMode.end();
      opMode.close();
    });
  }

  @Test
  @DisplayName("Verify DefaultAutoOpMode constructs and initializes cleanly")
  public void testAutoOpModeConstruct() {
    assertDoesNotThrow(() -> {
      DefaultAutoOpMode opMode = new DefaultAutoOpMode();
      assertNotNull(opMode);
      opMode.start();
      opMode.periodic();
      opMode.end();
      opMode.close();
    });
  }
}
