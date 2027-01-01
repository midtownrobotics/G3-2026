package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import frc.lib.LoggedTunableNumber;
import frc.lib.TunableGains;
import frc.lib.Watchdawg;
import frc.robot.LoopToggles;
import frc.robot.LoopToggles.LoopToggle;

public class Flywheel extends SubsystemBase {
  private final FlywheelIO m_io;
  private final FlywheelIOInputsAutoLogged m_inputs = new FlywheelIOInputsAutoLogged();
  private final Alert m_talon1ConnectionAlert = new Alert("Flywheel TalonFX motor 1 is not connected",
      Level.MEDIUM);
  private final Alert m_talon2ConnectionAlert = new Alert("Flywheel TalonFX motor 2 is not connected",
      Level.MEDIUM);
  private final Alert m_stallAlert1 = new Alert("Flywheel motor 1 stalling", Level.MEDIUM);
  private final Alert m_stallAlert2 = new Alert("Flywheel motor 2 stalling", Level.MEDIUM);

  private final Watchdawg m_watchdog;
  private final LoopToggle m_loopEnabled = LoopToggles.create("Flywheel");
  private final Trigger m_isNearSetpointTrigger;

  private final LoggedTunableNumber m_shooterSetpointSpeed = new LoggedTunableNumber(
      "Flywheel/SetpointRPM", 0);
  private final LoggedTunableNumber m_openLoopTorqueAmps = new LoggedTunableNumber(
      "Flywheel/OpenLoopTorqueAmps", 0);

  private final TunableGains m_gains = new TunableGains("Flywheel", FlywheelIOTalonFX.kDefaultGains);

  private AngularVelocity m_tuningSetpoint = RPM.zero();
  private Current m_tuningTorqueCurrent = Amps.zero();

  public Flywheel(FlywheelIO io) {
    m_io = io;
    m_watchdog = new Watchdawg(getClass());
    Tunables.publish("TuningModes/Flywheel", tuningMode());
    Tunables.publish("TuningModes/FlywheelOpenLoopTorque", openLoopTorqueTuningMode());
    m_isNearSetpointTrigger = new Trigger(() -> isNearSetpoint(RPM.of(50)));
  }

  @Override
  public void periodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_watchdog.start();

    m_io.updateInputs(m_inputs);
    Logger.processInputs("Flywheel", m_inputs);

    m_gains.poll(hashCode(), m_io::setGains);

    LoggedTunableNumber.ifChanged(
        hashCode(), values -> m_tuningSetpoint = RPM.of(values[0]), m_shooterSetpointSpeed);
    LoggedTunableNumber.ifChanged(
        hashCode(), values -> m_tuningTorqueCurrent = Amps.of(values[0]), m_openLoopTorqueAmps);

    Logger.recordOutput("Flywheel/tuningSetpoint", m_tuningSetpoint);
    Logger.recordOutput("Flywheel/tuningTorqueCurrent", m_tuningTorqueCurrent);

    boolean motor1HighCurrent = m_inputs.statorCurrent1.gt(Amps.of(68));
    boolean motor1NotMoving = Math.abs(m_inputs.velocity1.in(RotationsPerSecond)) < 2;
    boolean motor2HighCurrent = m_inputs.statorCurrent2.gt(Amps.of(68));
    boolean motor2NotMoving = Math.abs(m_inputs.velocity2.in(RotationsPerSecond)) < 2;

    m_talon1ConnectionAlert.set(!m_inputs.motor1Connected);
    m_talon2ConnectionAlert.set(!m_inputs.motor2Connected);
    m_stallAlert1.set(motor1HighCurrent && motor1NotMoving);
    m_stallAlert2.set(motor2HighCurrent && motor2NotMoving);

    Logger.recordOutput("Flywheel/isNearSetpoint", isNearSetpointTrigger().getAsBoolean());

    m_watchdog.end("periodic");
  }

  public AngularVelocity getSpeed() {
    return m_inputs.velocity;
  }

  public AngularVelocity getSetpointSpeed() {
    return m_inputs.setpoint;
  }

  public boolean isNearSetpoint(AngularVelocity tolerance) {
    return getSpeed().isNear(getSetpointSpeed(), tolerance);
  }

  public Trigger isNearSetpointTrigger() {
    return m_isNearSetpointTrigger;
  }

  public Command setSpeedCommand(AngularVelocity speed) {
    return run(() -> m_io.setSpeed(speed));
  }

  public Command setSpeedCommand(Supplier<AngularVelocity> speedSupplier) {
    return run(() -> m_io.setSpeed(speedSupplier.get()));
  }

  public Command slowIdle() {
    return run(() -> m_io.setSpeed(RPM.of(100)));
  }

  public Command stop() {
    return runOnce(() -> m_io.stop());
  }

  public Command tuningMode() {
    return setSpeedCommand(() -> m_tuningSetpoint).withName("flywheelTuningMode");
  }

  public Command openLoopTorqueTuningMode() {
    return run(() -> m_io.setTorqueCurrent(m_tuningTorqueCurrent))
        .finallyDo(m_io::stop)
        .withName("flywheelOpenLoopTorqueTuning");
  }
}
