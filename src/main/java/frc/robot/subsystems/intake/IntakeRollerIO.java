package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface IntakeRollerIO {
  @AutoLog
  public static class IntakeRollerIOInputs {
    public AngularVelocity velocity = RPM.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Voltage setpoint = Volts.zero();
    public boolean motorConnected = false;
  }

  default void updateInputs(IntakeRollerIOInputs inputs) {
  }

  default void setVoltage(Voltage voltage) {
  }

  default void stop() {
  }
}
