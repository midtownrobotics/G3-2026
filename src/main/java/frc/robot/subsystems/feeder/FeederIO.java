package frc.robot.subsystems.feeder;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import frc.lib.Gains;

public interface FeederIO {
  @AutoLog
  public static class FeederIOInputs {
    public AngularVelocity velocity1 = RPM.zero();
		public AngularVelocity velocity2 = RPM.zero();
    public Voltage appliedVoltage1 = Volts.zero();
		public Voltage appliedVoltage2 = Volts.zero();
    public Current statorCurrent1 = Amps.zero();
    public Current supplyCurrent1 = Amps.zero();
		public Current statorCurrent2 = Amps.zero();
    public Current supplyCurrent2 = Amps.zero();
    public Current torqueCurrent1 = Amps.zero();
    public Current torqueCurrent2 = Amps.zero();
    public Distance fuelSensorDistance = Meters.of(Double.MAX_VALUE);
    public AngularVelocity setpoint = RPM.zero();
    public boolean motorConnected1 = false;
		public boolean motorConnected2 = false;
  }

  default void updateInputs(FeederIOInputs inputs) {
  }

  default void setSpeed(AngularVelocity speed) {
  }

  default void setVoltage(Voltage voltage) {
  }

  default void stop() {
  }

  default void setGains(Gains gains) {
  }
}
