package choreo.auto;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.util.ErrorMessages.requireNonNullParam;

import java.util.HashMap;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;

import choreo.Choreo.TrajectoryCache;
import choreo.Choreo.TrajectoryLogger;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import choreo.trajectory.TrajectorySample;
import choreo.util.ChoreoAllianceFlipUtil;

public class AutoFactory {
  static record AllianceContext(
      boolean useAllianceFlipping, Supplier<Optional<Alliance>> allianceGetter) {
    boolean allianceKnownOrIgnored() {
      return allianceGetter.get().isPresent() || !useAllianceFlipping;
    }

    boolean doFlip() {
      return useAllianceFlipping
          && allianceGetter
              .get()
              .orElseThrow(
                  () -> new RuntimeException("Flip check was called with an unknown alliance"))
              .equals(Alliance.RED);
    }

    Optional<Alliance> alliance() {
      return allianceGetter.get();
    }

    Supplier<Optional<Pose2d>> getFlippedPose(Optional<Pose2d> bluePose) {
      return ChoreoAllianceFlipUtil.optionalFlippedPose2d(
          bluePose, this::alliance, useAllianceFlipping);
    }
  }

  static class AutoBindings {
    private HashMap<String, Command> bindings = new HashMap<>();

    public AutoBindings() {
    }

    public AutoBindings bind(String name, Command cmd) {
      bindings.put(name, cmd);
      return this;
    }

    HashMap<String, Command> getBindings() {
      return bindings;
    }
  }

  private final TrajectoryCache trajectoryCache = new TrajectoryCache();
  private final Supplier<Pose2d> poseSupplier;
  private final Consumer<Pose2d> resetOdometry;
  private final Consumer<? extends TrajectorySample<?>> controller;
  private final AllianceContext allianceCtx;
  private final Mechanism driveSubsystem;
  private final AutoBindings bindings = new AutoBindings();
  private final TrajectoryLogger<? extends TrajectorySample<?>> trajectoryLogger;
  private final AutoRoutine voidRoutine;

  public <SampleType extends TrajectorySample<SampleType>> AutoFactory(
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetOdometry,
      Consumer<SampleType> controller,
      boolean useAllianceFlipping,
      Mechanism driveSubsystem,
      TrajectoryLogger<SampleType> trajectoryLogger) {
    requireNonNullParam(poseSupplier, "poseSupplier", "AutoFactory");
    requireNonNullParam(resetOdometry, "resetOdometry", "AutoFactory");
    requireNonNullParam(controller, "controller", "AutoFactory");
    requireNonNullParam(driveSubsystem, "driveSubsystem", "AutoFactory");
    requireNonNullParam(useAllianceFlipping, "useAllianceFlipping", "AutoFactory");

    this.poseSupplier = poseSupplier;
    this.resetOdometry = resetOdometry;
    this.controller = controller;
    this.driveSubsystem = driveSubsystem;
    this.allianceCtx = new AllianceContext(useAllianceFlipping, MatchState::getAlliance);
    this.trajectoryLogger = trajectoryLogger;
    HAL.reportUsage("ChoreoTrigger", 1, "AutoFactory");

    voidRoutine = new AutoRoutine(this, "VOID-ROUTINE", allianceCtx) {
      @Override
      public Command cmd() {
        return Command.noRequirements(coroutine -> {
        }).named("VoidAutoRoutine");
      }

      @Override
      public Command cmd(BooleanSupplier _finishCondition) {
        return cmd();
      }

      @Override
      public void poll() {
      }

      @Override
      public void reset() {
      }

      @Override
      public Trigger active() {
        return new Trigger(Scheduler.getDefault(), this.loop(), () -> true);
      }
    };
  }

  public <ST extends TrajectorySample<ST>> AutoFactory(
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetOdometry,
      Consumer<ST> controller,
      boolean useAllianceFlipping,
      Mechanism driveSubsystem) {
    this(
        poseSupplier,
        resetOdometry,
        controller,
        useAllianceFlipping,
        driveSubsystem,
        (sample, isStart) -> {
        });
  }

  public AutoRoutine newRoutine(String name) {

    if (RobotBase.isSimulation()) {
      trajectoryCache.clear();
    }

    return new AutoRoutine(this, name, allianceCtx);
  }

  AutoTrajectory trajectory(String trajectoryName, AutoRoutine routine, boolean useBindings) {
    Optional<? extends Trajectory<?>> optTrajectory = trajectoryCache.loadTrajectory(trajectoryName);
    Trajectory<?> trajectory;
    if (optTrajectory.isPresent()) {
      trajectory = optTrajectory.get();
    } else {
      trajectory = new Trajectory<SwerveSample>(trajectoryName, List.of(), List.of(), List.of());
    }
    return trajectory(trajectory, routine, useBindings);
  }

  AutoTrajectory trajectory(
      String trajectoryName, final int splitIndex, AutoRoutine routine, boolean useBindings) {
    Optional<? extends Trajectory<?>> optTrajectory = trajectoryCache.loadTrajectory(trajectoryName, splitIndex);
    Trajectory<?> trajectory;
    if (optTrajectory.isPresent()) {
      trajectory = optTrajectory.get();
    } else {
      trajectory = new Trajectory<SwerveSample>(trajectoryName, List.of(), List.of(), List.of());
    }
    return trajectory(trajectory, routine, useBindings);
  }

  <ST extends TrajectorySample<ST>> AutoTrajectory trajectory(
      Trajectory<ST> trajectory, AutoRoutine routine, boolean useBindings) {
    return trajectory(trajectory, routine, useBindings, Function.identity());
  }

  @SuppressWarnings("unchecked")
  <ST extends TrajectorySample<ST>> AutoTrajectory trajectory(
      Trajectory<ST> trajectory,
      AutoRoutine routine,
      boolean useBindings,
      Function<Trajectory<ST>, Trajectory<ST>> trajectoryTransform) {

    final Trajectory<ST> solidTrajectory = trajectoryTransform.apply(trajectory);
    final Consumer<ST> solidController = (Consumer<ST>) this.controller;
    return new AutoTrajectory(
        trajectory.name(),
        solidTrajectory,
        poseSupplier,
        resetOdometry,
        solidController,
        allianceCtx,
        (TrajectoryLogger<ST>) trajectoryLogger,
        driveSubsystem,
        routine,
        useBindings ? bindings : new AutoBindings());
  }

  public Command warmupCmd() {
    var autoTraj = trajectory("", voidRoutine, false);
    autoTraj.suppressWarnings();
    Command warmup = autoTraj.cmd().withTimeout(Seconds.of(0.5));
    return Command.noRequirements(coroutine -> coroutine.await(warmup))
        .named("Choreo Warmup Command");
  }

  public Command trajectoryCmd(String trajectoryName) {
    return trajectory(trajectoryName, voidRoutine, false).cmd();
  }

  public Command trajectoryCmd(
      String trajectoryName,
      final int splitIndex,
      Function<AutoTrajectory, AutoTrajectory> transform) {
    return transform.apply(trajectory(trajectoryName, splitIndex, voidRoutine, false)).cmd();
  }

  public Command trajectoryCmd(
      String trajectoryName, Function<AutoTrajectory, AutoTrajectory> transform) {
    return transform.apply(trajectory(trajectoryName, voidRoutine, false)).cmd();
  }

  public Command trajectoryCmd(String trajectoryName, final int splitIndex) {
    return trajectory(trajectoryName, splitIndex, voidRoutine, false).cmd();
  }

  public <ST extends TrajectorySample<ST>> Command trajectoryCmd(Trajectory<ST> trajectory) {
    return trajectory(trajectory, voidRoutine, false).cmd();
  }

  public Command resetOdometry(String trajectoryName) {
    return trajectory(trajectoryName, voidRoutine, false).resetOdometry();
  }

  public Command resetOdometry(String trajectoryName, final int splitIndex) {
    return trajectory(trajectoryName, splitIndex, voidRoutine, false).resetOdometry();
  }

  public <ST extends TrajectorySample<ST>> Command resetOdometry(Trajectory<ST> trajectory) {
    return trajectory(trajectory, voidRoutine, false).resetOdometry();
  }

  public Command resetOdometry(Supplier<Optional<Pose2d>> pose) {
    return driveSubsystem
        .run(coroutine -> pose.get().ifPresent(resetOdometry))
        .named("ResetOdometry");
  }

  public Command resetOdometry(Optional<Pose2d> pose, boolean doFlipForAlliance) {
    if (pose.isEmpty()) {

      return driveSubsystem.run(coroutine -> {
      }).named("ResetOdometry");
    }
    Supplier<Optional<Pose2d>> supplier = doFlipForAlliance ? allianceCtx.getFlippedPose(pose) : (() -> pose);
    return resetOdometry(supplier);
  }

  public AutoFactory bind(String name, Command cmd) {
    bindings.bind(name, cmd);
    return this;
  }

  public TrajectoryCache cache() {
    return trajectoryCache;
  }
}
