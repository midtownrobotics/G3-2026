package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;
import frc.lib.Gains;
import frc.lib.MotionProfile;

public interface TurretIO {
  @AutoLog
  public static class TurretIOInputs {
    public Angle position = Degrees.zero();
    public AngularVelocity velocity = DegreesPerSecond.zero();
    public Voltage appliedVoltage = Volts.zero();
    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();

    public Current torqueCurrent = Amps.zero();
    public Angle encoder1AbsolutePosition = Rotations.zero();
    public Angle encoder2AbsolutePosition = Rotations.zero();
    public Angle setpoint = Degrees.zero();

    public Angle closedLoopReference = Degrees.zero();
    public Angle closedLoopError = Degrees.zero();
    public boolean motorConnected = false;
  }

  default void updateInputs(TurretIOInputs inputs) {
  }

  default void setPosition(Angle angle) {
  }

  default void setVoltage(Voltage voltage) {
  }

  default void setTorqueCurrent(Current current) {
  }

  default void stop() {
  }

  default void setEncoderPosition(Angle angle) {
  }

  default void setGains(Gains gains) {
  }

  default void setMotionProfile(MotionProfile profile) {
  }
}
