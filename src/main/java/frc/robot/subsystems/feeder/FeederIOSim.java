package frc.robot.subsystems.feeder;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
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

public class FeederIOSim implements FeederIO {
  private static final double kGearRatio = 2.0;
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
  private static final double MOI = 0.001;

  private final DCMotorSim m_sim;
  private final PIDController m_controller = new PIDController(0.1, 0, 0);

  private double m_appliedVolts = 0.0;
  private boolean m_closedLoop = false;
  private AngularVelocity m_setpoint = RPM.zero();

  public FeederIOSim() {
    m_sim = new DCMotorSim(Models.angularPositionFromPhysicalConstants(MOTOR, MOI, kGearRatio), MOTOR);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    if (m_closedLoop) {
      m_appliedVolts = Math.clamp(
          m_controller.calculate(
              org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM), m_setpoint.in(RPM)),
          -12.0,
          12.0);
    }

    m_sim.setInputVoltage(m_appliedVolts);
    m_sim.update(0.02);

    inputs.velocity1 = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
		inputs.velocity2 = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
    inputs.appliedVoltage1 = Volts.of(m_appliedVolts);
		inputs.appliedVoltage2 = Volts.of(m_appliedVolts);
    inputs.statorCurrent1 = Amps.of(m_sim.getMotorCurrent());
		inputs.statorCurrent2 = Amps.of(m_sim.getMotorCurrent());
    inputs.supplyCurrent1 = Amps.of(m_sim.getMotorCurrent());
		inputs.supplyCurrent2 = Amps.of(m_sim.getMotorCurrent());

    inputs.fuelSensorDistance = Meters.of(Double.MAX_VALUE);
    inputs.setpoint = m_setpoint;
    inputs.motorConnected1 = true;
		inputs.motorConnected2 = true;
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
