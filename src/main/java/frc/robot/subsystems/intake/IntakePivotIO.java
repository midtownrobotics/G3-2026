package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface IntakePivotIO {
  @AutoLog
  public static class IntakePivotIOInputs {
    public Angle position = Degrees.zero();
    public AngularVelocity velocity = DegreesPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();
    public Angle encoderAbsolutePosition = Degrees.zero();
    public Angle setpoint = Degrees.zero();
    public boolean motorConnected = false;
  }

  default void updateInputs(IntakePivotIOInputs inputs) {
  }

  default void setPosition(Angle angle) {
  }

  default void setVoltage(Voltage voltage) {
  }

  default void stop() {
  }

  default void setEncoderPosition(Angle angle) {
  }

  default void setPID(double kP, double kI, double kD, double kG) {
  }

  default void setLowerSoftLimitEnabled(boolean enabled) {
  }
}
