package frc.robot.subsystems.feeder;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import frc.lib.tuning.Dashboard;
import frc.lib.command.Command;
import frc.lib.command.MechanismBase;
import org.wpilib.command3.Trigger;
import frc.lib.LoggedTunableNumber;
import frc.lib.TunableGains;
import frc.lib.Watchdawg;
import frc.robot.LoopToggles;
import frc.robot.LoopToggles.LoopToggle;

public class Feeder extends MechanismBase {
  private final FeederIO m_io;
  private final FeederIOInputsAutoLogged m_inputs = new FeederIOInputsAutoLogged();
  private final LinearFilter m_fuelSensorFilter;
  private final Trigger m_fuelSensorTrippedTrigger;
  private final Alert m_talonConnectionAlert = new Alert("Feeder TalonFX motor is not connected", Level.MEDIUM);
  private final Alert m_stallAlert = new Alert("Feeder stalling", Level.MEDIUM);
  private final Watchdawg m_watchdog;
  private final LoopToggle m_loopEnabled = LoopToggles.create("Feeder");

  private final LoggedTunableNumber m_speedSetpoint = new LoggedTunableNumber("Feeder/SpeedSetpointRPM", 0);
  private final LoggedTunableNumber m_feedSpeed = new LoggedTunableNumber("Feeder/feedSpeedRPM", 2500);
  private final LoggedTunableNumber m_reverseSpeed = new LoggedTunableNumber("Feeder/reverseSpeedRPM", -2500);

  private final TunableGains m_gains = new TunableGains("Feeder", FeederIOTalonFX.kDefaultGains);

  private Distance m_filteredSensorDistance = Meters.zero();

  private AngularVelocity m_tuningSetpoint = RPM.zero();

  public Feeder(FeederIO io) {
    m_io = io;
    m_fuelSensorFilter = LinearFilter.movingAverage(4);
    m_fuelSensorTrippedTrigger = new Trigger(this::getFuelSensorTripped).debounce(org.wpilib.units.Units.Seconds.of(0.1), DebounceType.FALLING);
    m_watchdog = new Watchdawg(getClass());

    Dashboard.putData("TuningModes/feeder", tuningMode());
  }

  @Override
  public void periodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_watchdog.start();

    m_io.updateInputs(m_inputs);
    Logger.processInputs("Feeder", m_inputs);

    m_gains.poll(hashCode(), m_io::setGains);

    LoggedTunableNumber.ifChanged(
        hashCode(), values -> m_tuningSetpoint = RPM.of(values[0]), m_speedSetpoint);

    Logger.recordOutput("Feeder/tuningSetpoint", m_tuningSetpoint);

    m_filteredSensorDistance = Meters.of(m_fuelSensorFilter.calculate(m_inputs.fuelSensorDistance.in(Meters)));

    Logger.recordOutput("Feeder/sensorFilteredDistance", m_filteredSensorDistance);

    boolean highCurrent = m_inputs.statorCurrent1.gt(Amps.of(30));
    boolean notMoving = m_inputs.velocity1.abs(RPM) < 120;

    m_talonConnectionAlert.set(!m_inputs.motorConnected1);
    m_stallAlert.set(highCurrent && notMoving);

    Logger.recordOutput("Feeder/sensorTripped", getFuelSensorTripped());

    m_watchdog.end("periodic");
  }

  private boolean getFuelSensorTripped() {
    return m_filteredSensorDistance.lt(Inches.of(6.5));
  }

  public Trigger fuelSensorTripped() {
    return m_fuelSensorTrippedTrigger;
  }

  public Command setSpeedCommand(AngularVelocity angularVelocity) {
    return run(() -> m_io.setSpeed(angularVelocity)).finallyDo(() -> m_io.stop());
  }

  public Command runForward() {
    return run(() -> m_io.setSpeed(RPM.of(m_feedSpeed.get()))).finallyDo(() -> m_io.stop());
  }

  public Command stop() {
    return runOnce(() -> m_io.stop());
  }

  public Command runReverse() {
    return run(() -> m_io.setSpeed(RPM.of(m_reverseSpeed.get()))).finallyDo(() -> m_io.stop());
  }

  public Command tuningMode() {
    return run(() -> m_io.setSpeed(m_tuningSetpoint)).finallyDo(() -> m_io.stop());
  }
}
