package frc.robot.lib;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;

/**
 * Some CAN devices take longer to start up than others. Retry the configuration and tell the Driver
 * Station if it still fails.
 */
public final class PhoenixUtil {
    private static final int MAX_ATTEMPTS = 5;
    private static final double CONFIG_TIMEOUT_SECONDS = 0.25;

    private PhoenixUtil() {}

    /** Runs a device call until it succeeds or the attempts run out. */
    public static StatusCode tryUntilOk(Supplier<StatusCode> call) {
        var status = StatusCode.OK;
        for (int i = 0; i < MAX_ATTEMPTS; i++) {
            status = call.get();
            if (status.isOK()) {
                break;
            }
        }
        return status;
    }

    /**
     * Applies a full TalonFX configuration, retrying on failure and reporting if it still fails.
     */
    public static StatusCode applyConfig(TalonFX motor, TalonFXConfiguration config) {
        var status =
                tryUntilOk(() -> motor.getConfigurator().apply(config, CONFIG_TIMEOUT_SECONDS));
        if (!status.isOK()) {
            DriverStationErrors.reportError(
                    "TalonFX " + motor.getDeviceID() + " config failed: " + status, false);
        }
        return status;
    }

    /**
     * Applies a full CANcoder configuration, retrying on failure and reporting if it still fails.
     */
    public static StatusCode applyConfig(CANcoder encoder, CANcoderConfiguration config) {
        var status =
                tryUntilOk(() -> encoder.getConfigurator().apply(config, CONFIG_TIMEOUT_SECONDS));
        if (!status.isOK()) {
            DriverStationErrors.reportError(
                    "CANcoder " + encoder.getDeviceID() + " config failed: " + status, false);
        }
        return status;
    }

    /**
     * Applies a full CANrange configuration, retrying on failure and reporting if it still fails.
     */
    public static StatusCode applyConfig(CANrange sensor, CANrangeConfiguration config) {
        var status =
                tryUntilOk(() -> sensor.getConfigurator().apply(config, CONFIG_TIMEOUT_SECONDS));
        if (!status.isOK()) {
            DriverStationErrors.reportError(
                    "CANrange " + sensor.getDeviceID() + " config failed: " + status, false);
        }
        return status;
    }

    /** Applies a full CANdle configuration, retrying on failure and reporting if it still fails. */
    public static StatusCode applyConfig(CANdle candle, CANdleConfiguration config) {
        var status =
                tryUntilOk(() -> candle.getConfigurator().apply(config, CONFIG_TIMEOUT_SECONDS));
        if (!status.isOK()) {
            DriverStationErrors.reportError(
                    "CANdle " + candle.getDeviceID() + " config failed: " + status, false);
        }
        return status;
    }
}
