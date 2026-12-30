package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;
import frc.lib.Gains;
import frc.lib.PhoenixUtil;
import frc.robot.constants.Ports;

public class FlywheelIOTalonFX implements FlywheelIO {
  private static final double kGearRatio = 1.0;

  private static final Current kPeakTorqueCurrent = Amps.of(120);

  public static final Gains kDefaultGains = new Gains(10, 0, 0, 11.75, 0.2, 0, 0);

  private final TalonFX m_motor1;
  private final TalonFX m_motor2;

  private final StatusSignal<org.wpilib.units.measure.AngularVelocity> m_velocity1Signal;
  private final StatusSignal<org.wpilib.units.measure.AngularVelocity> m_velocity2Signal;
  private final StatusSignal<org.wpilib.units.measure.Voltage> m_appliedVoltsSignal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_statorCurrent1Signal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_statorCurrent2Signal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_supplyCurrent1Signal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_supplyCurrent2Signal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_torqueCurrent1Signal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_torqueCurrent2Signal;
  private final StatusSignal<Double> m_closedLoopReferenceSignal;
  private final StatusSignal<Double> m_closedLoopErrorSignal;

  private final VelocityTorqueCurrentFOC m_velocityRequest = new VelocityTorqueCurrentFOC(0);
  private final TorqueCurrentFOC m_torqueCurrentRequest = new TorqueCurrentFOC(0);
  private final VoltageOut m_voltageRequest = new VoltageOut(0);

  private AngularVelocity m_setpoint = RPM.zero();

  public FlywheelIOTalonFX() {
    m_motor1 = new TalonFX(Ports.kTurretShooter1.canId(), Ports.kTurretShooter1.canbus());
    m_motor2 = new TalonFX(Ports.kTurretShooter2.canId(), Ports.kTurretShooter2.canbus());

    TalonFXConfiguration config = new TalonFXConfiguration();

    config.Slot0 = toSlot0(kDefaultGains);
    config.MotorOutput
        .withNeutralMode(NeutralModeValue.Coast);
    config.Feedback
        .withSensorToMechanismRatio(kGearRatio);
    config.CurrentLimits
        .withStatorCurrentLimitEnable(true)
        .withStatorCurrentLimit(Amps.of(120));
    config.TorqueCurrent = new TorqueCurrentConfigs()
        .withPeakForwardTorqueCurrent(kPeakTorqueCurrent)
        .withPeakReverseTorqueCurrent(kPeakTorqueCurrent.unaryMinus());
    PhoenixUtil.tryUntilOk(5, () -> m_motor1.getConfigurator().apply(config));

    m_motor2.setControl(new Follower(m_motor1.getDeviceID(), MotorAlignmentValue.Opposed));

    m_velocity1Signal = m_motor1.getVelocity();
    m_velocity2Signal = m_motor2.getVelocity();
    m_appliedVoltsSignal = m_motor1.getMotorVoltage();
    m_statorCurrent1Signal = m_motor1.getStatorCurrent();
    m_statorCurrent2Signal = m_motor2.getStatorCurrent();
    m_supplyCurrent1Signal = m_motor1.getSupplyCurrent();
    m_supplyCurrent2Signal = m_motor2.getSupplyCurrent();
    m_torqueCurrent1Signal = m_motor1.getTorqueCurrent();
    m_torqueCurrent2Signal = m_motor2.getTorqueCurrent();
    m_closedLoopReferenceSignal = m_motor1.getClosedLoopReference();
    m_closedLoopErrorSignal = m_motor1.getClosedLoopError();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        m_velocity1Signal,
        m_velocity2Signal,
        m_appliedVoltsSignal,
        m_statorCurrent1Signal,
        m_statorCurrent2Signal,
        m_supplyCurrent1Signal,
        m_supplyCurrent2Signal,
        m_torqueCurrent1Signal,
        m_torqueCurrent2Signal,
        m_closedLoopReferenceSignal,
        m_closedLoopErrorSignal);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_velocity1Signal,
        m_velocity2Signal,
        m_appliedVoltsSignal,
        m_statorCurrent1Signal,
        m_statorCurrent2Signal,
        m_supplyCurrent1Signal,
        m_supplyCurrent2Signal,
        m_torqueCurrent1Signal,
        m_torqueCurrent2Signal,
        m_closedLoopReferenceSignal,
        m_closedLoopErrorSignal);

    inputs.velocity = m_velocity1Signal.getValue();
    inputs.appliedVoltage = m_appliedVoltsSignal.getValue();
    inputs.statorCurrent1 = m_statorCurrent1Signal.getValue();
    inputs.statorCurrent2 = m_statorCurrent2Signal.getValue();
    inputs.supplyCurrent1 = m_supplyCurrent1Signal.getValue();
    inputs.supplyCurrent2 = m_supplyCurrent2Signal.getValue();
    inputs.torqueCurrent1 = m_torqueCurrent1Signal.getValue();
    inputs.torqueCurrent2 = m_torqueCurrent2Signal.getValue();
    inputs.velocity1 = m_velocity1Signal.getValue();
    inputs.velocity2 = m_velocity2Signal.getValue();
    inputs.setpoint = m_setpoint;
    inputs.closedLoopReference = RotationsPerSecond.of(m_closedLoopReferenceSignal.getValue());
    inputs.closedLoopError = RotationsPerSecond.of(m_closedLoopErrorSignal.getValue());
    inputs.motor1Connected = m_motor1.isAlive();
    inputs.motor2Connected = m_motor2.isAlive();
  }

  @Override
  public void setSpeed(AngularVelocity speed) {
    m_setpoint = speed;
    m_motor1.setControl(m_velocityRequest.withVelocity(speed.in(RotationsPerSecond)));
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_motor1.setControl(m_voltageRequest.withOutput(voltage.in(Volts)));
  }

  @Override
  public void setTorqueCurrent(Current current) {
    m_motor1.setControl(m_torqueCurrentRequest.withOutput(current));
  }

  @Override
  public void bangBang(Voltage voltage, AngularVelocity targetSpeed) {
    m_setpoint = targetSpeed;
    setVoltage(voltage);
  }

  @Override
  public void stop() {
    m_setpoint = RPM.of(0);
    m_motor1.stopMotor();
  }

  private static Slot0Configs toSlot0(Gains gains) {
    return new Slot0Configs()
        .withKP(gains.kP())
        .withKI(gains.kI())
        .withKD(gains.kD())
        .withKS(gains.kS())
        .withKV(gains.kV())
        .withKA(gains.kA())

        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign);
  }

  @Override
  public void setGains(Gains gains) {
    PhoenixUtil.tryUntilOk(5, () -> m_motor1.getConfigurator().apply(toSlot0(gains)));
  }
}
