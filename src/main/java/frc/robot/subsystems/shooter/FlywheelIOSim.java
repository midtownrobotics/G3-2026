package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.simulation.DCMotorSim;
import frc.lib.Gains;

public class FlywheelIOSim implements FlywheelIO {
  private static final double kGearRatio = 2.0 / 3.0;
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(2);

  private static final double MOI = 0.004;

  private final DCMotorSim m_sim;
  private final PIDController m_controller = new PIDController(0.05, 0, 0);

  private double m_appliedVolts = 0.0;
  private boolean m_closedLoop = false;
  private AngularVelocity m_setpoint = RPM.zero();

  public FlywheelIOSim() {
    m_sim = new DCMotorSim(Models.angularPositionFromPhysicalConstants(MOTOR, MOI, kGearRatio), MOTOR);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    if (m_closedLoop) {
      m_appliedVolts = Math.clamp(
          m_controller.calculate(
              org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM), m_setpoint.in(RPM)),
          -12.0,
          12.0);
    }

    m_sim.setInputVoltage(m_appliedVolts);
    m_sim.update(0.02);

    inputs.velocity = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
    inputs.appliedVoltage = Volts.of(m_appliedVolts);
    inputs.statorCurrent1 = Amps.of(m_sim.getMotorCurrent() / 2.0);
    inputs.statorCurrent2 = Amps.of(m_sim.getMotorCurrent() / 2.0);
    inputs.supplyCurrent1 = Amps.of(m_sim.getMotorCurrent() / 2.0);
    inputs.supplyCurrent2 = Amps.of(m_sim.getMotorCurrent() / 2.0);
    inputs.velocity1 = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
    inputs.velocity2 = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
    inputs.setpoint = m_setpoint;
    inputs.motor1Connected = true;
    inputs.motor2Connected = true;
  }

  @Override
  public void setSpeed(AngularVelocity speed) {
    m_closedLoop = true;
    m_setpoint = speed;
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
  public void setGains(Gains gains) {

    m_controller.setPID(gains.kP(), gains.kI(), gains.kD());
  }
}
