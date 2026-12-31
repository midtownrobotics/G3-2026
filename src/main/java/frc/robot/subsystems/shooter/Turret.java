package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import frc.lib.LoggedTunableNumber;
import frc.lib.TunableGains;
import frc.lib.TunableMotionProfile;
import frc.lib.Watchdawg;
import frc.robot.LoopToggles;
import frc.robot.LoopToggles.LoopToggle;

public class Turret extends SubsystemBase {
  private final TurretIO m_io;
  private final TurretIOInputsAutoLogged m_inputs = new TurretIOInputsAutoLogged();
  private final Alert m_talonConnectionAlert = new Alert("Turret TalonFX motor is not connected", Level.MEDIUM);
  private final Alert m_stallAlert = new Alert("Turret motor stalling", Level.MEDIUM);
  private final Watchdawg m_watchdog;
  private final LoopToggle m_loopEnabled = LoopToggles.create("Turret");
  private final Trigger m_isNearSetpointTrigger;

  private final LoggedTunableNumber m_turretSetpointAngleDegrees = new LoggedTunableNumber(
      "Turret/SetpointDegrees", 0);
  private final LoggedTunableNumber m_openLoopTorqueAmps = new LoggedTunableNumber(
      "Turret/OpenLoopTorqueAmps", 0);

  private final TunableGains m_gains = new TunableGains("Turret", TurretIOTalonFX.kDefaultGains);
  private final TunableMotionProfile m_motionProfile = new TunableMotionProfile(
      "Turret", TurretIOTalonFX.kDefaultMotionProfile);

  private Angle m_tuningSetpoint = Degrees.zero();
  private Current m_tuningTorqueCurrent = Amps.zero();

  public Turret(TurretIO io) {
    m_io = io;
    m_watchdog = new Watchdawg(getClass());
    Tunables.publish("TuningModes/Turret", tuningMode());
    Tunables.publish("TuningModes/TurretOpenLoopTorque", openLoopTorqueTuningMode());
    m_isNearSetpointTrigger = new Trigger(() -> isNearSetpoint(Degrees.of(5)));
  }

  @Override
  public void periodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_watchdog.start();

    m_io.updateInputs(m_inputs);
    Logger.processInputs("Turret", m_inputs);

    m_gains.poll(hashCode(), m_io::setGains);
    m_motionProfile.poll(hashCode(), m_io::setMotionProfile);

    LoggedTunableNumber.ifChanged(
        hashCode(), values -> m_tuningSetpoint = Degrees.of(values[0]), m_turretSetpointAngleDegrees);
    LoggedTunableNumber.ifChanged(
        hashCode(), values -> m_tuningTorqueCurrent = Amps.of(values[0]), m_openLoopTorqueAmps);

    Logger.recordOutput("Turret/tuningSetpoint", m_tuningSetpoint);
    Logger.recordOutput("Turret/tuningTorqueCurrent", m_tuningTorqueCurrent);

    m_talonConnectionAlert.set(!m_inputs.motorConnected);
    m_stallAlert.set(m_inputs.statorCurrent.gt(Amps.of(68)));

    Logger.recordOutput("Turret/angle", getAngle());
    Logger.recordOutput("Turret/isNearSetpoint", isNearSetpointTrigger().getAsBoolean());

    m_watchdog.end("periodic");
  }

  public Angle getAngle() {
    return m_inputs.position;
  }

  public Angle getSetpointAngle() {
    return m_inputs.setpoint;
  }

  public boolean isNearSetpoint(Angle tolerance) {
    return getAngle().isNear(getSetpointAngle(), tolerance);
  }

  public Trigger isNearSetpointTrigger() {
    return m_isNearSetpointTrigger;
  }

  public Command setAngleCommand(Angle angle) {
    return run(() -> m_io.setPosition(angle));
  }

	public Command setEncoderAngleCommand(Angle angle) {
		return Commands.runOnce(() -> m_io.setEncoderPosition(angle));
	}

	public Command zeroEncoderAngleCommand() {
		return setEncoderAngleCommand(Degrees.of(90));
	}

  public Command setAngleCommand(Supplier<Angle> angle) {
    return run(() -> m_io.setPosition(angle.get()));
  }

  public Command stop() {
    return run(() -> m_io.stop());
  }

  public Command tuningMode() {
    return setAngleCommand(() -> m_tuningSetpoint).withName("turretTuningMode");
  }

  public Command openLoopTorqueTuningMode() {
    return run(() -> m_io.setTorqueCurrent(m_tuningTorqueCurrent))
        .finallyDo(m_io::stop)
        .withName("turretOpenLoopTorqueTuning");
  }
}
