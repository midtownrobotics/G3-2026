package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.units.measure.Voltage;
import org.wpilib.simulation.DCMotorSim;

public class IntakeRollerIOSim implements IntakeRollerIO {
  private static final double kGearRatio = 1.0;
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
  private static final double MOI = 0.001;

  private final DCMotorSim m_sim;
  private double m_appliedVolts = 0.0;
  private Voltage m_setpoint = Volts.zero();

  public IntakeRollerIOSim() {
    m_sim = new DCMotorSim(Models.angularPositionFromPhysicalConstants(MOTOR, MOI, kGearRatio), MOTOR);
  }

  @Override
  public void updateInputs(IntakeRollerIOInputs inputs) {
    m_sim.setInputVoltage(m_appliedVolts);
    m_sim.update(0.02);

    inputs.velocity = RPM.of(org.wpilib.units.Units.RadiansPerSecond.of(m_sim.getAngularVelocity()).in(org.wpilib.units.Units.RPM));
    inputs.appliedVoltage = Volts.of(m_appliedVolts);
    inputs.statorCurrent = Amps.of(m_sim.getMotorCurrent());
    inputs.supplyCurrent = Amps.of(m_sim.getMotorCurrent());
    inputs.setpoint = m_setpoint;
    inputs.motorConnected = true;
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_appliedVolts = Math.clamp(voltage.in(Volts), -12.0, 12.0);
    m_setpoint = voltage;
  }

  @Override
  public void stop() {
    m_appliedVolts = 0.0;
    m_setpoint = Volts.zero();
  }
}
