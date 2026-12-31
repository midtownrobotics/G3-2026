package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.filter.LinearFilter;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import frc.lib.LoggedTunableNumber;
import frc.lib.Watchdawg;
import frc.robot.LoopToggles;
import frc.robot.LoopToggles.LoopToggle;

public class IntakePivot extends SubsystemBase {
  private final IntakePivotIO m_io;
  private final IntakePivotIOInputsAutoLogged m_inputs = new IntakePivotIOInputsAutoLogged();
  private final Trigger m_currentSpikeTrigger;
  private final LinearFilter m_currentSpikeFilter;
  private final Alert m_talonConnectionAlert = new Alert("IntakePivot TalonFX motor is not connected",
      Level.MEDIUM);
  private final Alert m_stallAlert = new Alert("IntakePivot stalling", Level.MEDIUM);
  private final Watchdawg m_watchdog;
  private final LoopToggle m_loopEnabled = LoopToggles.create("IntakePivot");

  private final LoggedTunableNumber m_setpointAngle = new LoggedTunableNumber("IntakePivot/SetpointAngleDegrees", 0);

  private Angle m_tuningSetpoint = Degrees.zero();

  public IntakePivot(IntakePivotIO io) {
    m_io = io;
    m_currentSpikeFilter = LinearFilter.movingAverage(5);
    m_currentSpikeTrigger = new Trigger(this::getIsCurrentSpiking);
    m_watchdog = new Watchdawg(getClass());
    Tunables.publish("TuningModes/IntakePivot", tuningMode());
  }

  @Override
  public void periodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_watchdog.start();

    m_io.updateInputs(m_inputs);
    Logger.processInputs("IntakePivot", m_inputs);

    LoggedTunableNumber.ifChanged(
        hashCode(), values -> m_tuningSetpoint = Degrees.of(values[0]), m_setpointAngle);

    Logger.recordOutput("IntakePivot/currentSpike", getIsCurrentSpiking());
    Logger.recordOutput("IntakePivot/tuningSetpoint", m_tuningSetpoint);

    boolean highCurrent = m_inputs.statorCurrent.gt(Amps.of(68));

    m_talonConnectionAlert.set(!m_inputs.motorConnected);
    m_stallAlert.set(highCurrent);

    m_watchdog.end("periodic");
  }

  private boolean getIsCurrentSpiking() {
    return Amps.of(m_currentSpikeFilter.calculate(m_inputs.statorCurrent.in(Amps))).gt(Amps.of(20));
  }

  public Command stow() {
    return run(() -> m_io.setPosition(Degrees.of(40)));
  }

  public Command intake() {
    return run(() -> m_io.setVoltage(Volts.of(-3)));
  }

  public Command tuningMode() {
    return run(() -> m_io.setPosition(m_tuningSetpoint)).withName("intakePivotTuningMode");
  }

  public Angle getAngle() {
    return m_inputs.position;
  }

  public Command setAngle(Supplier<Angle> angle) {
    return run(() -> m_io.setPosition(angle.get()));
  }

  public Command setAngle(Angle angle) {
    return setAngle(() -> angle);
  }

  public Command setVoltage(Voltage volts) {
    return run(() -> m_io.setVoltage(volts));
  }

  public Trigger getCurrentSpikeTrigger() {
    return m_currentSpikeTrigger;
  }

	public boolean isDown() {
		return getAngle().isNear(Degrees.of(0), Degrees.of(5));
	}

  public void setLowerSoftLimitEnabled(boolean enabled) {
    m_io.setLowerSoftLimitEnabled(enabled);
  }

  public Command setLowerSoftLimitEnabledCommand(boolean enabled) {
    return Commands.runOnce(() -> setLowerSoftLimitEnabled(enabled));
  }

  public void setEncoderPosition(Angle angle) {
    m_io.setEncoderPosition(angle);
  }
}
