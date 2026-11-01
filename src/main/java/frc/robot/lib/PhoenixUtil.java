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
