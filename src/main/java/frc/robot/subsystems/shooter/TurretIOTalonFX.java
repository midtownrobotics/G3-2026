package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;
import frc.lib.Gains;
import frc.lib.MotionProfile;
import frc.lib.PhoenixUtil;
import frc.robot.constants.Ports;

public class TurretIOTalonFX implements TurretIO {
  private static final double kRotorToSensorRatio = 60.0 / 12;
  private static final double kSensorToMechanismRatio = 82.0 / 10;

  private static final Angle kLowSoftLimit = Degrees.of(-90);
  private static final Angle kHighSoftLimit = Degrees.of(270);

  private static final Current kPeakTorqueCurrent = Amps.of(60);

  public static final Gains kDefaultGains = new Gains(7000, 0, 80, 5, 0, 0, 0);

  public static final MotionProfile kDefaultMotionProfile = new MotionProfile(8, 9);

  private final TalonFX m_motor;
  private final CANcoder m_encoder1;

  private final StatusSignal<Angle> m_positionSignal;
  private final StatusSignal<org.wpilib.units.measure.AngularVelocity> m_velocitySignal;
  private final StatusSignal<org.wpilib.units.measure.Voltage> m_appliedVoltsSignal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_statorCurrentSignal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_supplyCurrentSignal;
  private final StatusSignal<org.wpilib.units.measure.Current> m_torqueCurrentSignal;
  private final StatusSignal<Double> m_closedLoopReferenceSignal;
  private final StatusSignal<Double> m_closedLoopErrorSignal;
  private final StatusSignal<Angle> m_encoder1AbsolutePosition;

  private final MotionMagicTorqueCurrentFOC m_positionRequest = new MotionMagicTorqueCurrentFOC(0);
  private final TorqueCurrentFOC m_torqueCurrentRequest = new TorqueCurrentFOC(0);
  private final VoltageOut m_voltageRequest = new VoltageOut(0);

  private Angle m_setpoint = Degrees.zero();

  public TurretIOTalonFX() {
    m_motor = new TalonFX(Ports.kTurretYaw.canId(), Ports.kTurretYaw.canbus());
    m_encoder1 = new CANcoder(Ports.kTurretYawEncoder1.canId(), Ports.kTurretYawEncoder1.canbus());

    TalonFXConfiguration config = new TalonFXConfiguration();

    config.Slot0 = toSlot0(kDefaultGains);

    config.Feedback = new FeedbackConfigs()

        .withSensorToMechanismRatio(kSensorToMechanismRatio * kRotorToSensorRatio);

    config.MotorOutput = new MotorOutputConfigs()
        .withNeutralMode(NeutralModeValue.Brake)
        .withInverted(InvertedValue.CounterClockwise_Positive);

    config.MotionMagic = toMotionMagic(kDefaultMotionProfile);

    config.CurrentLimits = new CurrentLimitsConfigs()
        .withStatorCurrentLimitEnable(true)
        .withStatorCurrentLimit(Amps.of(60))
        .withSupplyCurrentLimitEnable(true)
        .withSupplyCurrentLimit(Amps.of(40));

    config.TorqueCurrent = new TorqueCurrentConfigs()
        .withPeakForwardTorqueCurrent(kPeakTorqueCurrent)
        .withPeakReverseTorqueCurrent(kPeakTorqueCurrent.unaryMinus());

    config.OpenLoopRamps = new OpenLoopRampsConfigs()
        .withVoltageOpenLoopRampPeriod(Seconds.of(0.25))
        .withTorqueOpenLoopRampPeriod(Seconds.of(0.25));

    config.ClosedLoopRamps = new ClosedLoopRampsConfigs()
        .withTorqueClosedLoopRampPeriod(Seconds.of(0.05));

    config.SoftwareLimitSwitch = new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitEnable(true)
        .withForwardSoftLimitThreshold(kHighSoftLimit)
        .withReverseSoftLimitEnable(true)
        .withReverseSoftLimitThreshold(kLowSoftLimit);

    PhoenixUtil.tryUntilOk(5, () -> m_motor.getConfigurator().apply(config));

    CANcoderConfiguration encoder1Config = new CANcoderConfiguration();
    CANcoderConfiguration encoder2Config = new CANcoderConfiguration();

    encoder1Config.MagnetSensor.withMagnetOffset(Rotations.of(-0.18994140625))
        .withSensorDirection(SensorDirectionValue.Clockwise_Positive);

    encoder2Config.MagnetSensor.withMagnetOffset(Rotations.of(0.21484375));

    PhoenixUtil.tryUntilOk(5, () -> m_encoder1.getConfigurator().apply(encoder1Config));

    m_positionSignal = m_motor.getPosition();
    m_velocitySignal = m_motor.getVelocity();
    m_appliedVoltsSignal = m_motor.getMotorVoltage();
    m_statorCurrentSignal = m_motor.getStatorCurrent();
    m_supplyCurrentSignal = m_motor.getSupplyCurrent();
    m_torqueCurrentSignal = m_motor.getTorqueCurrent();
    m_closedLoopReferenceSignal = m_motor.getClosedLoopReference();
    m_closedLoopErrorSignal = m_motor.getClosedLoopError();
    m_encoder1AbsolutePosition = m_encoder1.getAbsolutePosition();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        m_positionSignal,
        m_velocitySignal,
        m_appliedVoltsSignal,
        m_statorCurrentSignal,
        m_supplyCurrentSignal,
        m_torqueCurrentSignal,
        m_closedLoopReferenceSignal,
        m_closedLoopErrorSignal,
        m_encoder1AbsolutePosition);

    m_motor.setPosition(Degrees.of(90));
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        m_positionSignal,
        m_velocitySignal,
        m_appliedVoltsSignal,
        m_statorCurrentSignal,
        m_supplyCurrentSignal,
        m_torqueCurrentSignal,
        m_closedLoopReferenceSignal,
        m_closedLoopErrorSignal,
        m_encoder1AbsolutePosition);

    inputs.position = m_positionSignal.getValue();
    inputs.velocity = m_velocitySignal.getValue();
    inputs.appliedVoltage = m_appliedVoltsSignal.getValue();
    inputs.statorCurrent = m_statorCurrentSignal.getValue();
    inputs.supplyCurrent = m_supplyCurrentSignal.getValue();
    inputs.torqueCurrent = m_torqueCurrentSignal.getValue();
    inputs.closedLoopReference = Rotations.of(m_closedLoopReferenceSignal.getValue());
    inputs.closedLoopError = Rotations.of(m_closedLoopErrorSignal.getValue());
    inputs.encoder1AbsolutePosition = m_encoder1AbsolutePosition.getValue();

    inputs.setpoint = m_setpoint;
    inputs.motorConnected = m_motor.isAlive();
  }

  @Override
  public void setPosition(Angle angle) {
    m_setpoint = mapAngleToLimits(angle);
    m_motor.setControl(m_positionRequest.withPosition(m_setpoint));
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_motor.setControl(m_voltageRequest.withOutput(voltage));
  }

  @Override
  public void setTorqueCurrent(Current current) {
    m_motor.setControl(m_torqueCurrentRequest.withOutput(current));
  }

  @Override
  public void stop() {
    m_motor.stopMotor();
  }

  @Override
  public void setEncoderPosition(Angle angle) {
    m_motor.setPosition(angle);
  }

  private Angle mapAngleToLimits(Angle angle) {

    double mappedDegrees = (angle.in(Degrees) - kLowSoftLimit.in(Degrees) + 360) % 360
        + kLowSoftLimit.in(Degrees);
    return Degrees.of(mappedDegrees);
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

  private static MotionMagicConfigs toMotionMagic(MotionProfile profile) {
    return new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(profile.cruiseVelocity())
        .withMotionMagicAcceleration(profile.acceleration())
        .withMotionMagicJerk(profile.jerk());
  }

  @Override
  public void setGains(Gains gains) {
    PhoenixUtil.tryUntilOk(5, () -> m_motor.getConfigurator().apply(toSlot0(gains)));
  }

  @Override
  public void setMotionProfile(MotionProfile profile) {
    PhoenixUtil.tryUntilOk(5, () -> m_motor.getConfigurator().apply(toMotionMagic(profile)));
  }
}
