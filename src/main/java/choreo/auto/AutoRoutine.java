package choreo.auto;

import static org.wpilib.util.Alert.Level.MEDIUM;

import choreo.auto.AutoFactory.AllianceContext;
import choreo.trajectory.Trajectory;
import choreo.trajectory.TrajectorySample;
import choreo.util.ChoreoAlert;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Timer;
import org.wpilib.event.EventLoop;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import java.util.function.BooleanSupplier;

public class AutoRoutine {

  private final AutoFactory factory;

  private final EventLoop loop = new EventLoop();

  private final String name;

  public String getName() { return name; }

  final AllianceContext allianceCtx;

  private boolean isActive = false;

  private final Trigger isActiveTrigger =
      new Trigger(loop, () -> isActive && org.wpilib.driverstation.RobotState.isEnabled());

  private boolean isIdle = true;

  private final Trigger isIdleTrigger = new Trigger(loop, () -> isIdle);

  boolean isKilled = false;

  private int pollCount = 0;

  private double cycleTimestamp = 0;

  AutoRoutine(AutoFactory factory, String name, AllianceContext allianceHelper) {
    this.factory = factory;
    this.name = name;
    this.allianceCtx = allianceHelper;
  }

  public Trigger active() {
    return isActiveTrigger;
  }

  public void poll() {
    if (org.wpilib.driverstation.RobotState.isDisabled() || !allianceCtx.allianceKnownOrIgnored() || isKilled) {
      isActive = false;
      return;
    }
    pollCount++;
    cycleTimestamp = Timer.getTimestamp();
    loop.poll();
    isActive = true;
  }

  public EventLoop loop() {
    return loop;
  }

  public Trigger observe(BooleanSupplier condition) {
    return new Trigger(loop, condition);
  }

  int pollCount() {
    return pollCount;
  }

  double cycleTimestamp() {
    return cycleTimestamp;
  }

  void updateIdle(boolean isIdle) {
    this.isIdle = isIdle;
  }

  public void reset() {
    pollCount = 0;
    cycleTimestamp = 0;
    isActive = false;
  }

  public void kill() {
    CommandScheduler.getInstance().cancelAll();
    if (isKilled) {
      return;
    }
    reset();
    ChoreoAlert.alert("Killed an auto loop", MEDIUM).set(true);
    isKilled = true;
  }

  public Trigger idle() {
    return isIdleTrigger;
  }

  public AutoTrajectory trajectory(String trajectoryName) {
    return factory.trajectory(trajectoryName, this, true);
  }

  public AutoTrajectory trajectory(String trajectoryName, final int splitIndex) {
    return factory.trajectory(trajectoryName, splitIndex, this, true);
  }

  public <SampleType extends TrajectorySample<SampleType>> AutoTrajectory trajectory(
      Trajectory<SampleType> trajectory) {
    return factory.trajectory(trajectory, this, true);
  }

  public Trigger anyDone(AutoTrajectory trajectory, AutoTrajectory... trajectories) {
    return anyDoneDelayed(0, trajectory, trajectories);
  }

  public Trigger anyDoneDelayed(
      int cyclesToDelay, AutoTrajectory trajectory, AutoTrajectory... trajectories) {
    var trigger = trajectory.doneDelayed(cyclesToDelay);
    for (int i = 0; i < trajectories.length; i++) {
      trigger = trigger.or(trajectories[i].doneDelayed(cyclesToDelay));
    }
    return trigger.and(this.active());
  }

  public Trigger anyActive(AutoTrajectory trajectory, AutoTrajectory... trajectories) {
    var trigger = trajectory.active();
    for (int i = 0; i < trajectories.length; i++) {
      trigger = trigger.or(trajectories[i].active());
    }
    return trigger.and(this.active());
  }

  public Trigger allInactive(AutoTrajectory trajectory, AutoTrajectory... trajectories) {
    var trigger = trajectory.inactive();
    for (int i = 0; i < trajectories.length; i++) {
      trigger = trigger.and(trajectories[i].inactive());
    }
    return trigger.and(this.active());
  }

  public Command cmd() {
    return cmd(() -> false);
  }

  public Command cmd(BooleanSupplier finishCondition) {
    return Commands.either(
        Commands.run(this::poll)
            .finallyDo(this::reset)
            .until(() -> org.wpilib.driverstation.RobotState.isDisabled() || finishCondition.getAsBoolean())
            .withName(name),
        Commands.runOnce(
            () -> {
              ChoreoAlert.alert("Alliance not known when starting routine", MEDIUM).set(true);
              kill();
            }),
        allianceCtx::allianceKnownOrIgnored);
  }
}
