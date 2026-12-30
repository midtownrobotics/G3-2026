package frc.robot.subsystems.indexer;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface InexerIO {
  @AutoLog
  public static class IndexerIOInputs {
    public AngularVelocity velocity = RPM.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public AngularVelocity setpoint = RPM.zero();
    public boolean motorConnected = false;
  }

  default void updateInputs(IndexerIOInputs inputs) {
  }

  default void setSpeed(AngularVelocity speed) {
  }

  default void setVoltage(Voltage voltage) {
  }

  default void stop() {
  }

  default void setPID(double kP, double kI, double kD) {
  }
}
