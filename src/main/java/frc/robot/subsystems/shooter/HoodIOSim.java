package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.simulation.DCMotorSim;
import frc.lib.Gains;

public class HoodIOSim implements HoodIO {
  private static final double kGearRatio = 266.0;
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);

  private static final double MOI = 0.005;

  private final DCMotorSim m_sim;
  private final PIDController m_controller = new PIDController(20.0, 0, 0);

  private double m_appliedVolts = 0.0;
  private boolean m_closedLoop = false;
  private Angle m_setpoint = Degrees.zero();

  public HoodIOSim() {
    m_sim = new DCMotorSim(Models.angularPositionFromPhysicalConstants(MOTOR, MOI, kGearRatio), MOTOR);
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    if (m_closedLoop) {
      m_appliedVolts = Math.clamp(
          m_controller.calculate(
              org.wpilib.units.Units.Radians.of(m_sim.getAngularPosition()).in(org.wpilib.units.Units.Rotations), m_setpoint.in(Rotations)),
          -12.0,
          12.0);
    }

    m_sim.setInputVoltage(m_appliedVolts);
    m_sim.update(0.02);

    inputs.position = Rotations.of(org.wpilib.units.Units.Radians.of(m_sim.getAngularPosition()).in(org.wpilib.units.Units.Rotations));
    inputs.velocity = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
    inputs.appliedVoltage = Volts.of(m_appliedVolts);
    inputs.statorCurrent = Amps.of(m_sim.getMotorCurrent());
    inputs.supplyCurrent = Amps.of(m_sim.getMotorCurrent());
    inputs.encoderAbsolutePosition = Rotations.of(org.wpilib.units.Units.Radians.of(m_sim.getAngularPosition()).in(org.wpilib.units.Units.Rotations));
    inputs.setpoint = m_setpoint;
    inputs.motorConnected = true;
  }

  @Override
  public void setPosition(Angle angle) {
    m_closedLoop = true;
    m_setpoint = angle;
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
    m_sim.setState(angle.in(Rotations) * kGearRatio * 2 * Math.PI, 0);
  }

  @Override
  public void setGains(Gains gains) {

    m_controller.setPID(gains.kP(), gains.kI(), gains.kD());
  }
}
