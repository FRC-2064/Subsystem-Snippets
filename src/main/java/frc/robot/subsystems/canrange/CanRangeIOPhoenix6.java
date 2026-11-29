package frc.robot.subsystems.canrange;

import static frc.robot.subsystems.canrange.CanRangeConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.signals.MeasurementHealthValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

/** Real Phoenix 6 CANrange Time-of-Flight sensor IO. */
public class CanRangeIOPhoenix6 implements CanRangeIO {
  protected final CANrange sensor = new CANrange(CAN_ID, BUS);

  private final StatusSignal<Distance> distance = sensor.getDistance();
  private final StatusSignal<Boolean> isDetected = sensor.getIsDetected();
  private final StatusSignal<Double> signalStrength = sensor.getSignalStrength();
  private final StatusSignal<Double> ambientSignal = sensor.getAmbientSignal();
  private final StatusSignal<MeasurementHealthValue> health = sensor.getMeasurementHealth();
  private final StatusSignal<Voltage> supplyVoltage = sensor.getSupplyVoltage();

  public CanRangeIOPhoenix6() {
    var config = new CANrangeConfiguration();
    config.ToFParams.UpdateMode = UPDATE_MODE;
    config.ProximityParams.withProximityThreshold(PROXIMITY_THRESHOLD)
        .withProximityHysteresis(PROXIMITY_HYSTERESIS)
        .withMinSignalStrengthForValidMeasurement(MIN_SIGNAL_STRENGTH);
    config.FovParams.withFOVCenterX(FOV_CENTER_X)
        .withFOVCenterY(FOV_CENTER_Y)
        .withFOVRangeX(FOV_RANGE_X)
        .withFOVRangeY(FOV_RANGE_Y);
    PhoenixUtil.applyConfig(sensor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(FAST_SIGNAL_RATE, distance, isDetected);
    BaseStatusSignal.setUpdateFrequencyForAll(
        SLOW_SIGNAL_RATE, signalStrength, ambientSignal, health, supplyVoltage);
    ParentDevice.optimizeBusUtilizationForAll(sensor);
  }

  @Override
  public void updateInputs(CanRangeIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        distance, isDetected, signalStrength, ambientSignal, health, supplyVoltage);
    inputs.connected = sensor.isConnected();
    inputs.distance = distance.getValue();
    inputs.hardwareDetected = isDetected.getValue();
    inputs.signalStrength = signalStrength.getValueAsDouble();
    inputs.ambientSignal = ambientSignal.getValueAsDouble();
    inputs.health = health.getValue();
    inputs.supplyVoltage = supplyVoltage.getValue();
  }
}
