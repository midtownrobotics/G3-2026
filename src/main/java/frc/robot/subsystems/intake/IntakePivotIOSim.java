package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.simulation.SingleJointedArmSim;

public class IntakePivotIOSim implements IntakePivotIO {

  private static final double kGearRatio = (50.0 / 12.0) * (60.0 / 20.0) * (48.0 / 16.0);
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);

  private static final double ARM_LENGTH = 0.4;
  private static final double ARM_MASS = 3.0;

  private static final double MOI = SingleJointedArmSim.estimateMOI(ARM_LENGTH, ARM_MASS);

  private final SingleJointedArmSim m_sim;
  private final ProfiledPIDController m_controller;

  private double m_appliedVolts = 0.0;
  private boolean m_closedLoop = false;
  private double m_kG = 0.5;
  private Angle m_setpoint = Degrees.zero();

  public IntakePivotIOSim() {
    m_sim = new SingleJointedArmSim(
        MOTOR,
        kGearRatio,
        MOI,
        ARM_LENGTH,
        Math.toRadians(-10),
        Math.toRadians(60),
        true,
        Math.toRadians(0));

    m_controller = new ProfiledPIDController(
        3.0,
        0,
        0,
        new TrapezoidProfile.Constraints(
            Math.toRadians(180),
            Math.toRadians(1000)
        ));
    m_controller.setTolerance(Math.toRadians(1));
  }

  @Override
  public void updateInputs(IntakePivotIOInputs inputs) {
    if (m_closedLoop) {
      double feedforward = Math.cos(m_sim.getAngle()) * m_kG;
      m_appliedVolts = Math.clamp(m_controller.calculate(m_sim.getAngle()) + feedforward, -12.0, 12.0);
    }

    m_sim.setInputVoltage(m_appliedVolts);
    m_sim.update(0.02);

    inputs.position = Radians.of(m_sim.getAngle());
    inputs.velocity = RadiansPerSecond.of(m_sim.getVelocity());
    inputs.appliedVoltage = Volts.of(m_appliedVolts);
    inputs.statorCurrent = Amps.of(m_sim.getMotorCurrent());
    inputs.supplyCurrent = Amps.of(m_sim.getMotorCurrent());
    inputs.encoderAbsolutePosition = Radians.of(m_sim.getAngle());
    inputs.setpoint = m_setpoint;
    inputs.motorConnected = true;
  }

  @Override
  public void setPosition(Angle angle) {
    m_closedLoop = true;
    m_setpoint = angle;
    m_controller.setGoal(angle.in(Radians));
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_closedLoop = false;
    m_appliedVolts = Math.clamp(voltage.in(Volts), -12.0, 12.0);
  }

  @Override
  public void stop() {
    m_closedLoop = false;
    m_appliedVolts = 0.0;
  }

  @Override
  public void setEncoderPosition(Angle angle) {

    m_sim.setState(angle.in(Radians), 0);
  }

  @Override
  public void setPID(double kP, double kI, double kD, double kG) {
    m_controller.setPID(kP, kI, kD);
    m_kG = kG;
  }
}
