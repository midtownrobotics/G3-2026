package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.Logger;

import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.lib.Watchdawg;
import frc.robot.LoopToggles;
import frc.robot.LoopToggles.LoopToggle;

public class IntakeRoller extends SubsystemBase {
  private final IntakeRollerIO m_io;
  private final IntakeRollerIOInputsAutoLogged m_inputs = new IntakeRollerIOInputsAutoLogged();
  private final Alert m_talonConnectionAlert = new Alert("IntakeRoller TalonFX motor is not connected",
      Level.MEDIUM);
  private final Alert m_stallAlert = new Alert("IntakeRoller stalling", Level.MEDIUM);
  private final Watchdawg m_watchdog;
  private final LoopToggle m_loopEnabled = LoopToggles.create("IntakeRoller");

  public IntakeRoller(IntakeRollerIO io) {
    m_io = io;
    m_watchdog = new Watchdawg(getClass());
  }

  @Override
  public void periodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_watchdog.start();
    m_io.updateInputs(m_inputs);
    Logger.processInputs("IntakeRoller", m_inputs);

    boolean highCurrent = m_inputs.statorCurrent.gt(Amps.of(68));
    boolean notMoving = m_inputs.velocity.abs(RPM) < 120;

    m_talonConnectionAlert.set(!m_inputs.motorConnected);
    m_stallAlert.set(highCurrent && notMoving);

    m_watchdog.end("periodic");
  }

  public Command intake() {
    return run(() -> m_io.setVoltage(Volts.of(7)));
  }

  public Command reverseIntake() {
    return run(() -> m_io.setVoltage(Volts.of(-3)));
  }

  public Command stow() {
    return run(() -> m_io.setVoltage(Volts.of(4)));
  }

  public Command stop() {
    return run(() -> m_io.stop());
  }
}
