package choreo.auto;

import static choreo.util.ChoreoAlert.allianceNotReady;

import java.util.Optional;
import java.util.OptionalInt;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert.Level;

import choreo.Choreo.TrajectoryLogger;
import choreo.auto.AutoFactory.AllianceContext;
import choreo.auto.AutoFactory.AutoBindings;
import choreo.trajectory.DifferentialSample;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.trajectory.TrajectorySample;
import choreo.util.ChoreoAlert;
import choreo.util.ChoreoAlert.MultiAlert;
import choreo.util.ChoreoAllianceFlipUtil;

public class AutoTrajectory {

  private static final MultiAlert triggerTimeNegative = ChoreoAlert
      .multiAlert(causes -> "Trigger time cannot be negative for " + causes, Level.HIGH);
  private static final MultiAlert triggerTimeAboveMax = ChoreoAlert.multiAlert(
      causes -> "Trigger time cannot be greater than total trajectory time for " + causes + ".",
      Level.HIGH);
  private static final MultiAlert eventNotFound = ChoreoAlert
      .multiAlert(causes -> "Event Markers " + causes + " not found.", Level.HIGH);
  private static final MultiAlert noSamples = ChoreoAlert
      .multiAlert(causes -> "Trajectories " + causes + " have no samples.", Level.HIGH);
  private static final MultiAlert noInitialPose = ChoreoAlert.multiAlert(
      causes -> "Unable to get initial pose for trajectories " + causes + ".", Level.HIGH);

  final String name;
  final Trajectory<? extends TrajectorySample<?>> trajectory;
  final TrajectoryLogger<? extends TrajectorySample<?>> trajectoryLogger;
  final Supplier<Pose2d> poseSupplier;
  final Consumer<Pose2d> resetOdometry;
  final Consumer<? extends TrajectorySample<?>> controller;
  final AllianceContext allianceCtx;
  final Mechanism driveSubsystem;
  final AutoRoutine routine;
  final AutoBindings bindings;

  private final Timer activeTimer = new Timer();
  private final Timer inactiveTimer = new Timer();

  private boolean isActive = false;

  private boolean isCompleted = false;

  private boolean warnUser = true;

  <SampleType extends TrajectorySample<SampleType>> AutoTrajectory(
      String name,
      Trajectory<SampleType> trajectory,
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetOdometry,
      Consumer<SampleType> controller,
      AllianceContext allianceCtx,
      TrajectoryLogger<SampleType> trajectoryLogger,
      Mechanism driveSubsystem,
      AutoRoutine routine,
      AutoBindings bindings) {
    this.name = name;
    this.trajectory = trajectory;
    this.poseSupplier = poseSupplier;
    this.resetOdometry = resetOdometry;
    this.controller = controller;
    this.allianceCtx = allianceCtx;
    this.driveSubsystem = driveSubsystem;
    this.routine = routine;
    this.trajectoryLogger = trajectoryLogger;
    this.bindings = bindings;

    bindings.getBindings().forEach((key, value) -> active().and(atTime(key)).onTrue(value));
  }

  @SuppressWarnings("unchecked")
  private void logTrajectory(boolean starting) {
    var sampleOpt = trajectory.getInitialSample(false);
    if (sampleOpt.isEmpty()) {
      return;
    }
    var sample = sampleOpt.get();
    if (sample instanceof SwerveSample) {
      TrajectoryLogger<SwerveSample> swerveLogger = (TrajectoryLogger<SwerveSample>) trajectoryLogger;
      Trajectory<SwerveSample> swerveTrajectory = (Trajectory<SwerveSample>) trajectory;
      swerveLogger.accept(swerveTrajectory, starting);
    } else if (sample instanceof DifferentialSample) {
      TrajectoryLogger<DifferentialSample> differentialLogger = (TrajectoryLogger<DifferentialSample>) trajectoryLogger;
      Trajectory<DifferentialSample> differentialTrajectory = (Trajectory<DifferentialSample>) trajectory;
      differentialLogger.accept(differentialTrajectory, starting);
    }
    ;
  }

  private void cmdInitialize() {
    activeTimer.start();
    inactiveTimer.stop();
    inactiveTimer.reset();
    isActive = true;
    isCompleted = false;
    logTrajectory(true);
  }

  @SuppressWarnings("unchecked")
  private void cmdExecute() {
    if (!allianceCtx.allianceKnownOrIgnored()) {
      allianceNotReady.set(true);
      return;
    }
    var sampleOpt = trajectory.sampleAt(activeTimer.get(), allianceCtx.doFlip());
    if (sampleOpt.isEmpty()) {
      return;
    }
    var sample = sampleOpt.get();
    if (sample instanceof SwerveSample swerveSample) {
      var swerveController = (Consumer<SwerveSample>) this.controller;
      swerveController.accept(swerveSample);
    } else if (sample instanceof DifferentialSample differentialSample) {
      var differentialController = (Consumer<DifferentialSample>) this.controller;
      differentialController.accept(differentialSample);
    }
  }

  @SuppressWarnings("unchecked")
  private void cmdEnd(boolean interrupted) {
    activeTimer.stop();
    activeTimer.reset();
    inactiveTimer.start();
    isActive = false;
    isCompleted = !interrupted;

    if (!interrupted && allianceCtx.allianceKnownOrIgnored()) {
      var sampleOpt = trajectory.getFinalSample(allianceCtx.doFlip());
      if (sampleOpt.isPresent()) {
        var sample = sampleOpt.get();
        if (sample instanceof SwerveSample swerveSample) {
          var swerveController = (Consumer<SwerveSample>) this.controller;
          swerveController.accept(swerveSample);
        } else if (sample instanceof DifferentialSample differentialSample) {
          var differentialController = (Consumer<DifferentialSample>) this.controller;
          differentialController.accept(differentialSample);
        }
      }
    }

    logTrajectory(false);
  }

  private boolean cmdIsFinished() {
    return activeTimer.get() > trajectory.getTotalTime()
        || !routine.active().getAsBoolean()
        || !allianceCtx.allianceKnownOrIgnored();
  }

  void suppressWarnings() {
    warnUser = false;
  }

  public Command cmd() {
    if (trajectory.samples().isEmpty() && warnUser) {
      return driveSubsystem.run(coroutine -> noSamples.addCause(name)).named("Trajectory_" + name);
    }
    return driveSubsystem
        .run(
            coroutine -> {
              cmdInitialize();

              while (true) {
                cmdExecute();
                if (cmdIsFinished()) {
                  break;
                }
                coroutine.yield();
              }
              cmdEnd(false);
            })
        .whenCanceled(() -> cmdEnd(true))
        .named("Trajectory_" + name);
  }

  public Command spawnCmd() {
    return Command.noRequirements(coroutine -> coroutine.fork(cmd()))
        .named("Trajectory_" + name + "_Spawner");
  }

  public Command resetOdometry() {
    return driveSubsystem
        .run(
            coroutine -> getInitialPose()
                .ifPresentOrElse(
                    resetOdometry,
                    () -> {
                      if (warnUser) {
                        noInitialPose.addCause(name);
                      }
                    }))
        .named("Trajectory_ResetOdometry_" + name);
  }

  @SuppressWarnings("unchecked")
  public <SampleType extends TrajectorySample<SampleType>> Trajectory<SampleType> getRawTrajectory() {
    return (Trajectory<SampleType>) trajectory;
  }

  @SuppressWarnings("unchecked")
  public <SampleType extends TrajectorySample<SampleType>> AutoTrajectory mirrorX() {
    return new AutoTrajectory(
        name,
        (Trajectory<SampleType>) trajectory.mirrorX(),
        poseSupplier,
        resetOdometry,
        (Consumer<SampleType>) controller,
        allianceCtx,
        (TrajectoryLogger<SampleType>) trajectoryLogger,
        driveSubsystem,
        routine,
        bindings);
  }

  @SuppressWarnings("unchecked")
  public <SampleType extends TrajectorySample<SampleType>> AutoTrajectory mirrorY() {
    return new AutoTrajectory(
        name,
        (Trajectory<SampleType>) trajectory.mirrorY(),
        poseSupplier,
        resetOdometry,
        (Consumer<SampleType>) controller,
        allianceCtx,
        (TrajectoryLogger<SampleType>) trajectoryLogger,
        driveSubsystem,
        routine,
        bindings);
  }

  @SuppressWarnings("unchecked")
  public <SampleType extends TrajectorySample<SampleType>> AutoTrajectory rotateAround() {
    return new AutoTrajectory(
        name,
        (Trajectory<SampleType>) trajectory.rotateAround(),
        poseSupplier,
        resetOdometry,
        (Consumer<SampleType>) controller,
        allianceCtx,
        (TrajectoryLogger<SampleType>) trajectoryLogger,
        driveSubsystem,
        routine,
        bindings);
  }

  public Optional<Pose2d> getInitialPose() {
    if (!allianceCtx.allianceKnownOrIgnored()) {
      allianceNotReady.set(true);
      return Optional.empty();
    }
    return trajectory.getInitialPose(allianceCtx.doFlip());
  }

  public Optional<Pose2d> getFinalPose() {
    if (!allianceCtx.allianceKnownOrIgnored()) {
      allianceNotReady.set(true);
      return Optional.empty();
    }
    return trajectory.getFinalPose(allianceCtx.doFlip());
  }

  public Optional<ChassisVelocities> getInitialChassisVelocities() {
    if (!allianceCtx.allianceKnownOrIgnored()) {
      allianceNotReady.set(true);
      return Optional.empty();
    }
    return trajectory.getInitialSample(allianceCtx.doFlip())
        .map(TrajectorySample::getChassisVelocities);
  }

  public Optional<ChassisVelocities> getFinalChassisVelocities() {
    if (!allianceCtx.allianceKnownOrIgnored()) {
      allianceNotReady.set(true);
      return Optional.empty();
    }
    return trajectory.getFinalSample(allianceCtx.doFlip())
        .map(TrajectorySample::getChassisVelocities);
  }

  public Optional<Pose2d> getUnflippedInitialPose() {
    return trajectory.getInitialPose(false);
  }

  public Optional<Pose2d> getUnflippedFinalPose() {
    return trajectory.getFinalPose(false);
  }

  public Optional<ChassisVelocities> getUnflippedInitialChassisVelocities() {
    return trajectory.getInitialSample(false).map(TrajectorySample::getChassisVelocities);
  }

  public Optional<ChassisVelocities> getUnflippedFinalChassisVelocities() {
    return trajectory.getFinalSample(false).map(TrajectorySample::getChassisVelocities);
  }

  public Trigger active() {
    return routine.active().and(new Trigger(Scheduler.getDefault(), routine.loop(), () -> this.isActive));
  }

  public Trigger inactive() {
    return active().negate();
  }

  private Trigger enterExitTrigger(Trigger enter, Trigger exit) {
    return new Trigger(
        Scheduler.getDefault(),
        routine.loop(),
        new BooleanSupplier() {
          private boolean output = false;

          @Override
          public boolean getAsBoolean() {
            if (enter.getAsBoolean()) {
              output = true;
            }
            if (exit.getAsBoolean()) {
              output = false;
            }
            return output;
          }
        });
  }

  public Trigger done() {
    return doneDelayed(0);
  }

  public Trigger doneDelayed(double seconds) {
    return timeTrigger(seconds, inactiveTimer)
        .and(new Trigger(Scheduler.getDefault(), routine.loop(), () -> isCompleted));
  }

  public Trigger doneFor(double seconds) {
    return enterExitTrigger(doneDelayed(0), doneDelayed(seconds));
  }

  public Trigger recentlyDone() {
    return enterExitTrigger(doneDelayed(0), routine.idle().negate());
  }

  public void chain(AutoTrajectory otherTrajectory) {
    done().onTrue(otherTrajectory.cmd());
  }

  private Trigger timeTrigger(double targetTime, Timer timer) {

    return new Trigger(
        Scheduler.getDefault(),
        routine.loop(),
        new BooleanSupplier() {
          double lastTimestamp = -1.0;
          OptionalInt pollTarget = OptionalInt.empty();

          @Override
          public boolean getAsBoolean() {
            if (!timer.isRunning()) {
              lastTimestamp = -1.0;
              pollTarget = OptionalInt.empty();
              return false;
            }
            double nowTimestamp = timer.get();
            try {
              boolean timeAligns = lastTimestamp < targetTime && nowTimestamp >= targetTime;
              if (pollTarget.isEmpty() && timeAligns) {
                pollTarget = OptionalInt.of(routine.pollCount());
                return true;
              } else if (pollTarget.isPresent() && routine.pollCount() == pollTarget.getAsInt()) {
                return true;
              } else if (pollTarget.isPresent()) {
                pollTarget = OptionalInt.empty();
                return false;
              }
              return false;
            } finally {
              lastTimestamp = nowTimestamp;
            }
          }
        });
  }

  public Trigger atTime(double timeSinceStart) {

    if (timeSinceStart < 0) {
      if (warnUser) {
        triggerTimeNegative.addCause(name);
      }
      return new Trigger(Scheduler.getDefault(), routine.loop(), () -> false);
    }

    if (timeSinceStart > trajectory.getTotalTime()) {
      if (warnUser) {
        triggerTimeAboveMax.addCause(name);
      }
      return new Trigger(Scheduler.getDefault(), routine.loop(), () -> false);
    }

    return timeTrigger(timeSinceStart, activeTimer);
  }

  public Trigger atTimeBeforeEnd(double timeBeforeEnd) {
    return atTime(trajectory.getTotalTime() - timeBeforeEnd);
  }

  public Trigger atTime(String eventName) {
    boolean foundEvent = false;
    Trigger trig = new Trigger(Scheduler.getDefault(), routine.loop(), () -> false);

    for (var event : trajectory.getEvents(eventName)) {

      trig = trig.or(atTime(event.timestamp));
      foundEvent = true;
    }

    if (!foundEvent && warnUser) {
      eventNotFound.addCause(name);
    }

    return trig;
  }

  private boolean withinTolerance(Rotation2d lhs, Rotation2d rhs, double toleranceRadians) {
    if (Math.abs(toleranceRadians) > Math.PI) {
      return true;
    }
    double dot = lhs.getCos() * rhs.getCos() + lhs.getSin() * rhs.getSin();

    return dot > Math.cos(toleranceRadians);
  }

  public Trigger atPose(Pose2d pose, double toleranceMeters, double toleranceRadians) {
    Pose2d flippedPose = ChoreoAllianceFlipUtil.flip(pose);
    return new Trigger(
        () -> {
          if (allianceCtx.allianceKnownOrIgnored()) {
            final Pose2d currentPose = poseSupplier.get();
            if (allianceCtx.doFlip()) {
              boolean transValid = currentPose.getTranslation()
                  .getDistance(flippedPose.getTranslation()) < toleranceMeters;
              boolean rotValid = withinTolerance(
                  currentPose.getRotation(), flippedPose.getRotation(), toleranceRadians);
              return transValid && rotValid;
            } else {
              boolean transValid = currentPose.getTranslation().getDistance(pose.getTranslation()) < toleranceMeters;
              boolean rotValid = withinTolerance(
                  currentPose.getRotation(), pose.getRotation(), toleranceRadians);
              return transValid && rotValid;
            }
          } else {
            allianceNotReady.set(true);
            return false;
          }
        })
        .and(active());
  }

  public Trigger atPose(String eventName, double toleranceMeters, double toleranceRadians) {
    boolean foundEvent = false;
    Trigger trig = new Trigger(() -> false);

    for (var event : trajectory.getEvents(eventName)) {

      Optional<Pose2d> poseOpt = trajectory

          .sampleAt(event.timestamp, false)
          .map(TrajectorySample::getPose);
      if (poseOpt.isPresent()) {
        trig = trig.or(atPose(poseOpt.get(), toleranceMeters, toleranceRadians));
        foundEvent = true;
      }
    }

    if (!foundEvent && warnUser) {
      eventNotFound.addCause(name);
    }

    return trig;
  }

  public Trigger atTranslation(Translation2d translation, double toleranceMeters) {
    Translation2d flippedTranslation = ChoreoAllianceFlipUtil.flip(translation);
    return new Trigger(
        () -> {
          if (allianceCtx.allianceKnownOrIgnored()) {
            final Translation2d currentTrans = poseSupplier.get().getTranslation();
            if (allianceCtx.doFlip()) {
              return currentTrans.getDistance(flippedTranslation) < toleranceMeters;
            } else {
              return currentTrans.getDistance(translation) < toleranceMeters;
            }
          } else {
            allianceNotReady.set(true);
            return false;
          }
        })
        .and(active());
  }

  public Trigger atTranslation(String eventName, double toleranceMeters) {
    boolean foundEvent = false;
    Trigger trig = new Trigger(() -> false);

    for (var event : trajectory.getEvents(eventName)) {

      Optional<Translation2d> translationOpt = trajectory

          .sampleAt(event.timestamp, false)
          .map(TrajectorySample::getPose)
          .map(Pose2d::getTranslation);
      if (translationOpt.isPresent()) {
        trig = trig.or(atTranslation(translationOpt.get(), toleranceMeters));
        foundEvent = true;
      }
    }

    if (!foundEvent && warnUser) {
      eventNotFound.addCause(name);
    }

    return trig;
  }

  public double[] collectEventTimes(String eventName) {
    double[] times = trajectory.getEvents(eventName).stream()
        .filter(e -> e.timestamp >= 0 && e.timestamp <= trajectory.getTotalTime())
        .mapToDouble(e -> e.timestamp)
        .toArray();

    if (times.length == 0 && warnUser) {
      eventNotFound.addCause("collectEvents(" + eventName + ")");
    }

    return times;
  }

  public Pose2d[] collectEventPoses(String eventName) {
    double[] times = collectEventTimes(eventName);
    Pose2d[] poses = new Pose2d[times.length];
    for (int i = 0; i < times.length; i++) {
      Pose2d pose = trajectory
          .sampleAt(times[i], false)
          .map(TrajectorySample::getPose)
          .get();
      poses[i] = pose;
    }
    return poses;
  }

  @Override
  public boolean equals(Object obj) {
    return obj instanceof AutoTrajectory traj && name.equals(traj.name);
  }
}
