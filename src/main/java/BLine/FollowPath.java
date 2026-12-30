package BLine;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;
import org.wpilib.util.Pair;

import BLine.Path.EventTrigger;
import BLine.Path.PathElement;
import BLine.Path.PathElementConstraint;
import BLine.Path.RotationTarget;
import BLine.Path.RotationTargetConstraint;
import BLine.Path.TranslationTarget;
import BLine.Path.TranslationTargetConstraint;

public class FollowPath implements Command {

  public enum RotationOverrideBehavior {

    RESPECT_CONSTRAINTS,

    BYPASS_CONSTRAINTS
  }

  private static final java.util.logging.Logger logger = java.util.logging.Logger.getLogger(FollowPath.class.getName());

  private static final double SEGMENT_EPSILON = 1e-6;

  private static final int NO_ACTIVE_ROTATION_INDEX = -1;

  private static Supplier<Double> timestampSupplier = Timer::getTimestamp;
  private static Consumer<Pair<String, Pose2d>> poseLoggingConsumer = value -> {
  };
  private static Consumer<Pair<String, Translation2d[]>> translationListLoggingConsumer = value -> {
  };
  private static Consumer<Pair<String, Double>> doubleLoggingConsumer = value -> {
  };
  private static Consumer<Pair<String, Boolean>> booleanLoggingConsumer = value -> {
  };
  private static final Map<String, Runnable> eventTriggerRegistry = new HashMap<>();
  private static volatile DoubleSupplier rotationOverrideSupplier = null;
  private static volatile RotationOverrideBehavior rotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS;

  private static void logDouble(String key, double value) {
    doubleLoggingConsumer.accept(new Pair<>(key, value));
  }

  private static void logBoolean(String key, boolean value) {
    booleanLoggingConsumer.accept(new Pair<>(key, value));
  }

  private static void logPose(String key, Pose2d value) {
    poseLoggingConsumer.accept(new Pair<>(key, value));
  }

  public static void registerEventTrigger(String key, Runnable action) {
    if (key == null || key.isEmpty() || action == null) {
      logger.warning("FollowPath: Ignoring invalid event trigger registration");
      return;
    }
    eventTriggerRegistry.put(key, action);
  }

  public static void registerEventTrigger(String key, Command command) {
    if (command == null) {
      logger.warning("FollowPath: Ignoring null command registration for key: " + key);
      return;
    }
    registerEventTrigger(key, () -> Scheduler.getDefault().schedule(command));
  }

  public static void overrideRotation(DoubleSupplier supplier) {
    overrideRotation(supplier, RotationOverrideBehavior.BYPASS_CONSTRAINTS);
  }

  public static void overrideRotation(
      DoubleSupplier supplier,
      RotationOverrideBehavior behavior) {
    if (supplier == null) {
      throw new IllegalArgumentException("Rotation override supplier must not be null");
    }
    if (behavior == null) {
      throw new IllegalArgumentException("Rotation override behavior must not be null");
    }

    rotationOverrideBehavior = behavior;
    rotationOverrideSupplier = supplier;
  }

  public static void clearRotationOverride() {
    rotationOverrideSupplier = null;
    rotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS;
  }

  private final PIDController translationController;
  private final PIDController rotationController;
  private final PIDController crossTrackController;

  private void configureControllers() {
    translationController.setTolerance(path.getEndTranslationToleranceMeters());
    rotationController.setTolerance(Math.toRadians(path.getEndRotationToleranceDeg()));
    crossTrackController.setTolerance(path.getEndTranslationToleranceMeters());
    rotationController.enableContinuousInput(-Math.PI, Math.PI);
  }

  public static void setPoseLoggingConsumer(Consumer<Pair<String, Pose2d>> poseLoggingConsumer) {
    if (poseLoggingConsumer == null) {
      return;
    }
    FollowPath.poseLoggingConsumer = poseLoggingConsumer;
  }

  public static void setTranslationListLoggingConsumer(
      Consumer<Pair<String, Translation2d[]>> translationListLoggingConsumer) {
    if (translationListLoggingConsumer == null) {
      return;
    }
    FollowPath.translationListLoggingConsumer = translationListLoggingConsumer;
  }

  public static void setBooleanLoggingConsumer(Consumer<Pair<String, Boolean>> booleanLoggingConsumer) {
    if (booleanLoggingConsumer == null) {
      return;
    }
    FollowPath.booleanLoggingConsumer = booleanLoggingConsumer;
  }

  public static void setDoubleLoggingConsumer(Consumer<Pair<String, Double>> doubleLoggingConsumer) {
    if (doubleLoggingConsumer == null) {
      return;
    }
    FollowPath.doubleLoggingConsumer = doubleLoggingConsumer;
  }

  static void setTimestampSupplier(Supplier<Double> supplier) {
    timestampSupplier = supplier == null ? Timer::getTimestamp : supplier;
  }

  private final Path path;
  private final Set<Mechanism> requirements;
  private final String name;
  private final Supplier<Pose2d> poseSupplier;
  private final Supplier<ChassisVelocities> robotRelativeSpeedsSupplier;
  private final Consumer<ChassisVelocities> robotRelativeSpeedsConsumer;
  private final Supplier<Boolean> shouldFlipPathSupplier;
  private final Supplier<Boolean> shouldMirrorPathSupplier;
  private final Consumer<Pose2d> poseResetConsumer;
  private final boolean useTRatioBasedTranslationHandoffs;

  private int rotationElementIndex = NO_ACTIVE_ROTATION_INDEX;
  private int translationElementIndex = 0;
  private int eventTriggerElementIndex = 0;

  private ChassisVelocities lastSpeeds = new ChassisVelocities();
  private double lastTimestamp = 0;
  private Pose2d pathInitStartPose = new Pose2d();
  private RotationProgress rotationProgress;
  private int previousRotationElementIndex = 0;
  private Rotation2d currentRotationTargetRad = new Rotation2d();
  private double currentRotationTargetInitRad = 0;
  private List<Pair<PathElement, PathElementConstraint>> pathElementsWithConstraints = new ArrayList<>();

  private int logCounter = 0;
  private ArrayList<Translation2d> robotTranslations = new ArrayList<>();
  private double cachedRemainingDistance = 0.0;
  private final Set<Integer> firedEventTriggerIndices = new HashSet<>();
  private int firedEventTriggerCount = 0;

  private record TranslationSegmentState(
      int startTranslationIndex,
      int endTranslationIndex,
      Translation2d startTranslation,
      Translation2d endTranslation,
      double segmentLength,
      double segmentProgress) {

    private boolean isDegenerate() {
      return segmentLength < SEGMENT_EPSILON;
    }
  }

  public static class Builder {
    private final Mechanism driveMechanism;
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisVelocities> robotRelativeSpeedsSupplier;
    private final Consumer<ChassisVelocities> robotRelativeSpeedsConsumer;
    private final PIDController translationController;
    private final PIDController rotationController;
    private final PIDController crossTrackController;

    private Supplier<Boolean> shouldFlipPathSupplier = () -> false;
    private Supplier<Boolean> shouldMirrorPathSupplier = () -> false;
    private Consumer<Pose2d> poseResetConsumer = (pose) -> {
    };
    private boolean useTRatioBasedTranslationHandoffs = false;

    public Builder(
        Mechanism driveMechanism,
        Supplier<Pose2d> poseSupplier,
        Supplier<ChassisVelocities> robotRelativeSpeedsSupplier,
        Consumer<ChassisVelocities> robotRelativeSpeedsConsumer,
        PIDController translationController,
        PIDController rotationController,
        PIDController crossTrackController) {
      this.driveMechanism = driveMechanism;
      this.poseSupplier = poseSupplier;
      this.robotRelativeSpeedsSupplier = robotRelativeSpeedsSupplier;
      this.robotRelativeSpeedsConsumer = robotRelativeSpeedsConsumer;
      this.translationController = translationController;
      this.rotationController = rotationController;
      this.crossTrackController = crossTrackController;
    }

    public Builder withShouldFlip(Supplier<Boolean> shouldFlipPathSupplier) {
      this.shouldFlipPathSupplier = shouldFlipPathSupplier;
      return this;
    }

    public Builder withDefaultShouldFlip() {
      this.shouldFlipPathSupplier = FollowPath::shouldFlipPath;
      return this;
    }

    public Builder withShouldMirror(Supplier<Boolean> shouldMirrorPathSupplier) {
      this.shouldMirrorPathSupplier = shouldMirrorPathSupplier;
      return this;
    }

    public Builder withPoseReset(Consumer<Pose2d> poseResetConsumer) {
      this.poseResetConsumer = poseResetConsumer;
      return this;
    }

    public Builder withTRatioBasedTranslationHandoffs(boolean enabled) {
      this.useTRatioBasedTranslationHandoffs = enabled;
      return this;
    }

    public FollowPath build(Path path) {
      return new FollowPath(
          path,
          driveMechanism,
          poseSupplier,
          robotRelativeSpeedsSupplier,
          robotRelativeSpeedsConsumer,
          shouldFlipPathSupplier,
          shouldMirrorPathSupplier,
          poseResetConsumer,
          useTRatioBasedTranslationHandoffs,
          translationController,
          rotationController,
          crossTrackController);
    }
  }

  private static boolean shouldFlipPath() {
    return MatchState.getAlliance().map(alliance -> alliance == Alliance.RED).orElse(false);
  }

  private FollowPath(
      Path path,
      Mechanism driveMechanism,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisVelocities> robotRelativeSpeedsSupplier,
      Consumer<ChassisVelocities> robotRelativeSpeedsConsumer,
      Supplier<Boolean> shouldFlipPathSupplier,
      Supplier<Boolean> shouldMirrorPathSupplier,
      Consumer<Pose2d> poseResetConsumer,
      boolean useTRatioBasedTranslationHandoffs,
      PIDController translationController,
      PIDController rotationController,
      PIDController crossTrackController) {
    if (translationController == null || rotationController == null || crossTrackController == null) {
      throw new IllegalArgumentException("Controllers must be provided and must not be null");
    }

    this.path = path.copy();
    this.poseSupplier = poseSupplier;
    this.robotRelativeSpeedsSupplier = robotRelativeSpeedsSupplier;
    this.robotRelativeSpeedsConsumer = robotRelativeSpeedsConsumer;
    this.shouldFlipPathSupplier = shouldFlipPathSupplier;
    this.shouldMirrorPathSupplier = shouldMirrorPathSupplier;
    this.poseResetConsumer = poseResetConsumer;
    this.useTRatioBasedTranslationHandoffs = useTRatioBasedTranslationHandoffs;
    this.translationController = translationController;
    this.rotationController = rotationController;
    this.crossTrackController = crossTrackController;

    configureControllers();

    this.requirements = Set.of(driveMechanism);
    this.name = "FollowPath";
  }

  @Override
  public String name() {
    return name;
  }

  @Override
  public Set<Mechanism> requirements() {
    return requirements;
  }

  @Override
  public void run(Coroutine coroutine) {
    initialize();
    while (true) {
      execute();
      if (isFinished()) {
        stopCommandedMotion();
        return;
      }
      coroutine.yield();
    }
  }

  @Override
  public void onCancel() {
    stopCommandedMotion();
  }

  private void initialize() {
    if (translationController == null || rotationController == null) {
      throw new IllegalArgumentException("Translation and rotation controllers must be provided and must not be null");
    }

    if (!path.isValid()) {
      logger.log(java.util.logging.Level.WARNING, "FollowPath: Path invalid - skipping initialization");
      return;
    }

    if (shouldFlipPathSupplier.get()) {
      path.flip();
    }
    if (shouldMirrorPathSupplier.get()) {
      path.mirror();
    }
    pathElementsWithConstraints = path.getPathElementsWithConstraintsNoWaypoints();

    if (pathElementsWithConstraints.isEmpty()) {
      throw new IllegalStateException("Path must contain at least one element");
    }

    Pose2d startPose = path.getStartPose(poseSupplier.get().getRotation());
    poseResetConsumer.accept(startPose);

    rotationElementIndex = NO_ACTIVE_ROTATION_INDEX;
    translationElementIndex = 0;
    eventTriggerElementIndex = 0;
    firedEventTriggerIndices.clear();
    firedEventTriggerCount = 0;
    lastTimestamp = timestampSupplier.get();
    pathInitStartPose = poseSupplier.get();
    lastSpeeds = robotRelativeSpeedsSupplier.get().toFieldRelative(pathInitStartPose.getRotation());
    rotationProgress = new RotationProgress(
        pathElementsWithConstraints.stream().map(Pair::getFirst).toList(), pathInitStartPose);
    previousRotationElementIndex = -1;
    currentRotationTargetInitRad = pathInitStartPose.getRotation().getRadians();
    rotationController.reset();
    translationController.reset();
    configureControllers();

    ArrayList<Translation2d> pathTranslations = new ArrayList<>();
    robotTranslations.clear();
    logCounter = 0;
    for (int i = 0; i < pathElementsWithConstraints.size(); i++) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        pathTranslations.add(((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation());
      }
    }
    logBoolean("FollowPath/useTRatioBasedTranslationHandoffs", useTRatioBasedTranslationHandoffs);
    translationListLoggingConsumer
        .accept(new Pair<>("FollowPath/pathTranslations", pathTranslations.toArray(Translation2d[]::new)));
  }

  private void execute() {
    if (!path.isValid()) {
      logger.log(java.util.logging.Level.WARNING, "FollowPath: Path invalid - skipping execution");
      stopCommandedMotion();
      return;
    }
    double now = timestampSupplier.get();
    double dt = now - lastTimestamp;
    lastTimestamp = now;
    logDouble("FollowPath/dtSeconds", dt);

    Pose2d currentPose = poseSupplier.get();

    if (translationElementIndex >= pathElementsWithConstraints.size()) {
      logger.warning("FollowPath: Translation element index out of bounds");
      stopCommandedMotion();
      return;
    }
    if (!isTranslationTargetAt(translationElementIndex)) {
      logger.warning("FollowPath: Expected TranslationTarget at index " + translationElementIndex);
      stopCommandedMotion();
      return;
    }

    int previousTranslationIndex = translationElementIndex;
    advanceTranslationTargets(currentPose);
    boolean translationHandoffOccurred = translationElementIndex != previousTranslationIndex;
    logBoolean("FollowPath/translationHandoffOccurred", translationHandoffOccurred);
    if (translationHandoffOccurred) {
      logDouble("FollowPath/translationHandoffFromIndex", (double) previousTranslationIndex);
      logDouble("FollowPath/translationHandoffToIndex", (double) translationElementIndex);
    }
    if (translationElementIndex >= pathElementsWithConstraints.size()
        || !isTranslationTargetAt(translationElementIndex)) {
      logger.warning("FollowPath: Invalid translation target after handoff at index " + translationElementIndex);
      stopCommandedMotion();
      return;
    }

    TranslationSegmentState currentSegment = getCurrentTranslationSegmentState(currentPose);
    logDouble("FollowPath/currentSegmentLengthMeters", currentSegment.segmentLength());
    logDouble("FollowPath/currentSegmentProgress", currentSegment.segmentProgress());
    logBoolean("FollowPath/currentSegmentDegenerate", currentSegment.isDegenerate());

    RotationProgress.Sample rotationSample = rotationProgress.update(
        currentPose.getTranslation(), translationElementIndex);
    rotationElementIndex = rotationSample.activeIndex() >= 0
        ? rotationSample.activeIndex()
        : NO_ACTIVE_ROTATION_INDEX;
    if (rotationSample.previousIndex() != previousRotationElementIndex) {
      previousRotationElementIndex = rotationSample.previousIndex();
      currentRotationTargetInitRad = currentPose.getRotation().getRadians();
    }
    logDouble("FollowPath/rotationPreviousElementIndex", (double) rotationSample.previousIndex());
    logDouble("FollowPath/segmentProgress", rotationSample.intervalProgress());

    processEventTriggers(currentPose);

    Translation2d targetTranslation = isTranslationTargetAt(translationElementIndex)
        ? ((TranslationTarget) pathElementsWithConstraints.get(translationElementIndex).getFirst()).translation()
        : currentPose.getTranslation();
    double remainingDistance = calculateRemainingPathDistance();
    double angleToTarget = Math.atan2(
        targetTranslation.getY() - currentPose.getTranslation().getY(),
        targetTranslation.getX() - currentPose.getTranslation().getX());

    if (!(pathElementsWithConstraints.get(translationElementIndex)
        .getSecond() instanceof TranslationTargetConstraint)) {
      logger.warning("FollowPath: Expected TranslationTargetConstraint at index " + translationElementIndex);
      stopCommandedMotion();
      return;
    }
    TranslationTargetConstraint translationConstraint = (TranslationTargetConstraint) pathElementsWithConstraints
        .get(translationElementIndex).getSecond();

    double rawTranslationControllerOutput = -translationController.calculate(remainingDistance, 0);
    double clampedTranslationControllerOutput = Math.clamp(
        rawTranslationControllerOutput,
        -translationConstraint.maxVelocityMetersPerSec(),
        translationConstraint.maxVelocityMetersPerSec());
    boolean shouldApplyTranslationMinimum = remainingDistance > path.getEndTranslationToleranceMeters();
    double translationControllerOutput = applyMinimumMagnitude(
        clampedTranslationControllerOutput,
        translationConstraint.minVelocityMetersPerSec(),
        translationConstraint.maxVelocityMetersPerSec(),
        remainingDistance,
        shouldApplyTranslationMinimum);
    boolean translationMinimumApplied = Math
        .abs(translationControllerOutput) > Math.abs(clampedTranslationControllerOutput) + 1e-9;
    logDouble("FollowPath/rawTranslationControllerOutput", rawTranslationControllerOutput);
    logDouble("FollowPath/clampedTranslationControllerOutput", clampedTranslationControllerOutput);
    logDouble("FollowPath/translationControllerOutput", translationControllerOutput);
    logDouble("FollowPath/minTranslationVelocityMetersPerSec", translationConstraint.minVelocityMetersPerSec());
    logDouble("FollowPath/maxTranslationVelocityMetersPerSec", translationConstraint.maxVelocityMetersPerSec());
    logBoolean("FollowPath/translationMinimumApplied", translationMinimumApplied);

    cachedRemainingDistance = remainingDistance;
    double vx = translationControllerOutput * Math.cos(angleToTarget);
    double vy = translationControllerOutput * Math.sin(angleToTarget);

    CrossTrack crossTrack = calculateCrossTrack(currentPose, currentSegment);
    logPose("FollowPath/closestPoint", new Pose2d(crossTrack.closestPoint(), currentPose.getRotation()));
    logDouble("FollowPath/crossTrackError", crossTrack.errorMeters());

    double crossTrackControllerOutput = currentSegment.isDegenerate()
        ? 0
        : -crossTrackController.calculate(crossTrack.errorMeters(), 0);
    logDouble("FollowPath/crossTrackControllerOutput", crossTrackControllerOutput);
    vx -= crossTrackControllerOutput * crossTrack.leftNormal().getX();
    vy -= crossTrackControllerOutput * crossTrack.leftNormal().getY();

    double targetRotationRad = rotationSample.headingRadians();
    int rotationConstraintIndex = rotationSample.activeIndex();
    boolean finalPositionReached = findNextTranslationTargetIndex(translationElementIndex + 1) < 0
        && remainingDistance <= path.getEndTranslationToleranceMeters();
    if (finalPositionReached) {

      targetRotationRad = rotationProgress.finalHeadingRadians();
      if (rotationConstraintIndex >= 0 || currentSegment.isDegenerate()) {
        rotationConstraintIndex = rotationProgress.finalElementIndex();
        rotationElementIndex = rotationConstraintIndex >= 0
            ? rotationConstraintIndex
            : NO_ACTIVE_ROTATION_INDEX;
      }
    }

    RotationTargetConstraint rotationConstraint;
    if (rotationConstraintIndex >= 0) {
      rotationConstraint = (RotationTargetConstraint) pathElementsWithConstraints
          .get(rotationConstraintIndex).getSecond();
      currentRotationTargetRad = ((RotationTarget) pathElementsWithConstraints
          .get(rotationConstraintIndex).getFirst()).rotation();
      logPose("FollowPath/rotationTargetPose", rotationProgress.targetPose(rotationConstraintIndex));
    } else {
      currentRotationTargetRad = new Rotation2d(targetRotationRad);
      rotationConstraint = new RotationTargetConstraint(
          path.getDefaultGlobalConstraints().getMaxVelocityDegPerSec(),
          path.getDefaultGlobalConstraints().getMaxAccelerationDegPerSec2());
    }

    logBoolean("FollowPath/rotationHasActiveTarget", rotationElementIndex != NO_ACTIVE_ROTATION_INDEX);
    targetRotationRad = MathUtil.angleModulus(targetRotationRad);
    double rotationPidOutput = rotationController.calculate(currentPose.getRotation().getRadians(), targetRotationRad);
    double rotationErrorRad = MathUtil.angleModulus(targetRotationRad - currentPose.getRotation().getRadians());
    double rawOmega = rotationPidOutput;
    double maxOmegaRadPerSec = Math.toRadians(rotationConstraint.maxVelocityDegPerSec());
    double minOmegaRadPerSec = Math.toRadians(rotationConstraint.minVelocityDegPerSec());
    double clampedOmega = Math.clamp(rawOmega, -maxOmegaRadPerSec, maxOmegaRadPerSec);
    boolean shouldApplyRotationMinimum = Math.abs(rotationErrorRad) > Math.toRadians(path.getEndRotationToleranceDeg());
    double omega = applyMinimumMagnitude(
        clampedOmega,
        minOmegaRadPerSec,
        maxOmegaRadPerSec,
        rotationErrorRad,
        shouldApplyRotationMinimum);
    boolean rotationMinimumApplied = Math.abs(omega) > Math.abs(clampedOmega) + 1e-9;

    DoubleSupplier activeRotationOverrideSupplier = rotationOverrideSupplier;
    RotationOverrideBehavior activeRotationOverrideBehavior = rotationOverrideBehavior;
    boolean rotationOverrideActive = activeRotationOverrideSupplier != null;
    boolean rotationOverrideBypassesConstraints = rotationOverrideActive &&
        activeRotationOverrideBehavior == RotationOverrideBehavior.BYPASS_CONSTRAINTS;
    double rotationOverrideOmegaRadPerSec = 0.0;
    if (rotationOverrideActive) {
      rotationOverrideOmegaRadPerSec = activeRotationOverrideSupplier.getAsDouble();
      omega = rotationOverrideOmegaRadPerSec;
      rotationMinimumApplied = false;
    }

    ChassisVelocities targetSpeeds = new ChassisVelocities(vx, vy, omega);
    targetSpeeds = ChassisRateLimiter.limit(
        targetSpeeds,
        lastSpeeds,
        dt,
        translationConstraint.maxAccelerationMetersPerSec2(),
        Math.toRadians(rotationConstraint.maxAccelerationDegPerSec2()),
        translationConstraint.maxVelocityMetersPerSec(),
        Math.toRadians(rotationConstraint.maxVelocityDegPerSec()));
    if (rotationOverrideBypassesConstraints) {
      targetSpeeds = new ChassisVelocities(
          targetSpeeds.vx,
          targetSpeeds.vy,
          rotationOverrideOmegaRadPerSec);
    }

    robotRelativeSpeedsConsumer.accept(targetSpeeds.toRobotRelative(currentPose.getRotation()));

    lastSpeeds = targetSpeeds;

    if (logCounter++ % 3 == 0) {
      robotTranslations.add(currentPose.getTranslation());

      if (robotTranslations.size() > 300) {

        robotTranslations.subList(0, robotTranslations.size() - 250).clear();
      }

      translationListLoggingConsumer
          .accept(new Pair<>("FollowPath/robotTranslations", robotTranslations.toArray(Translation2d[]::new)));
    }

    logDouble("FollowPath/remainingPathDistanceMeters", cachedRemainingDistance);
    logDouble("FollowPath/translationElementIndex", (double) translationElementIndex);
    logDouble("FollowPath/rotationElementIndex", (double) rotationElementIndex);
    logDouble("FollowPath/targetRotationDeg", Math.toDegrees(targetRotationRad));
    logDouble("FollowPath/rawRotationControllerOutput", rawOmega);
    logDouble("FollowPath/clampedRotationControllerOutput", clampedOmega);
    logDouble("FollowPath/rotationControllerOutput", omega);
    logDouble("FollowPath/rotationPidOutputRadPerSec", rotationPidOutput);
    logBoolean("FollowPath/rotationOverrideActive", rotationOverrideActive);
    logBoolean("FollowPath/rotationOverrideBypassesConstraints", rotationOverrideBypassesConstraints);
    logDouble("FollowPath/rotationOverrideOmegaRadPerSec", rotationOverrideOmegaRadPerSec);
    logDouble("FollowPath/outputOmegaRadPerSec", targetSpeeds.omega);
    logDouble("FollowPath/minRotationVelocityDegPerSec", rotationConstraint.minVelocityDegPerSec());
    logDouble("FollowPath/maxRotationVelocityDegPerSec", rotationConstraint.maxVelocityDegPerSec());
    logBoolean("FollowPath/rotationMinimumApplied", rotationMinimumApplied);
    logDouble("FollowPath/rotationErrorDeg",
        Math.toDegrees(currentRotationTargetRad.minus(currentPose.getRotation()).getRadians()));
    logDouble("FollowPath/currentRotationTargetInitRad", currentRotationTargetInitRad);
    logDouble("FollowPath/eventTriggerElementIndex", (double) eventTriggerElementIndex);
    logDouble("FollowPath/eventTriggersFiredCount", (double) firedEventTriggerCount);
  }

  private static double applyMinimumMagnitude(
      double value,
      double minimumMagnitude,
      double maximumMagnitude,
      double directionWhenZero,
      boolean enabled) {
    if (!enabled || minimumMagnitude <= 0) {
      return value;
    }

    double boundedMinimum = maximumMagnitude > 0
        ? Math.min(minimumMagnitude, maximumMagnitude)
        : minimumMagnitude;
    if (Math.abs(value) >= boundedMinimum) {
      return value;
    }

    double sign = Math.signum(value);
    if (sign == 0.0) {
      sign = Math.signum(directionWhenZero);
    }
    if (sign == 0.0) {
      sign = 1.0;
    }
    return sign * boundedMinimum;
  }

  private void stopCommandedMotion() {
    ChassisVelocities zeroSpeeds = new ChassisVelocities();
    robotRelativeSpeedsConsumer.accept(zeroSpeeds);
    lastSpeeds = zeroSpeeds;
  }

  private boolean isTranslationTargetAt(int index) {
    return index >= 0 &&
        index < pathElementsWithConstraints.size() &&
        pathElementsWithConstraints.get(index).getFirst() instanceof TranslationTarget;
  }

  private void advanceTranslationTargets(Pose2d currentPose) {
    while (true) {
      if (translationElementIndex >= pathElementsWithConstraints.size() ||
          !(pathElementsWithConstraints.get(translationElementIndex).getFirst() instanceof TranslationTarget)) {
        return;
      }

      int nextTranslationIndex = findNextTranslationTargetIndex(translationElementIndex + 1);
      if (nextTranslationIndex < 0) {
        return;
      }

      TranslationTarget currentTranslationTarget = (TranslationTarget) pathElementsWithConstraints
          .get(translationElementIndex).getFirst();
      double handoffRadius = currentTranslationTarget.intermediateHandoffRadiusMeters()
          .orElse(path.getDefaultGlobalConstraints().getIntermediateHandoffRadiusMeters());

      TranslationSegmentState currentSegment = getCurrentTranslationSegmentState(currentPose);
      if (!shouldHandoffTranslationTarget(currentPose, currentTranslationTarget, currentSegment, handoffRadius)) {
        return;
      }

      translationElementIndex = nextTranslationIndex;
    }
  }

  private boolean shouldHandoffTranslationTarget(
      Pose2d currentPose,
      TranslationTarget currentTranslationTarget,
      TranslationSegmentState currentSegment,
      double handoffRadius) {
    double distanceToTarget = currentPose.getTranslation().getDistance(currentTranslationTarget.translation());

    if (currentSegment.isDegenerate()) {
      return true;
    }

    if (!useTRatioBasedTranslationHandoffs) {
      return distanceToTarget <= handoffRadius;
    }

    double handoffThreshold = 1.0 - (handoffRadius / currentSegment.segmentLength());
    handoffThreshold = Math.max(0.0, Math.min(1.0, handoffThreshold));
    return currentSegment.segmentProgress() >= handoffThreshold
        || distanceToTarget <= handoffRadius;
  }

  private TranslationSegmentState getCurrentTranslationSegmentState(Pose2d currentPose) {
    if (translationElementIndex < 0 || translationElementIndex >= pathElementsWithConstraints.size() ||
        !(pathElementsWithConstraints.get(translationElementIndex).getFirst() instanceof TranslationTarget)) {
      Translation2d currentTranslation = currentPose.getTranslation();
      return new TranslationSegmentState(
          -1,
          translationElementIndex,
          currentTranslation,
          currentTranslation,
          0.0,
          1.0);
    }

    int startTranslationIndex = findPreviousTranslationTargetIndex(translationElementIndex - 1);
    Translation2d startTranslation = startTranslationIndex >= 0
        ? getTranslationAtIndex(startTranslationIndex)
        : pathInitStartPose.getTranslation();
    Translation2d endTranslation = getTranslationAtIndex(translationElementIndex);
    double segmentLength = startTranslation.getDistance(endTranslation);
    double segmentProgress = segmentLength < SEGMENT_EPSILON
        ? 1.0
        : calculateSegmentProjectionT(startTranslation, endTranslation, currentPose.getTranslation());

    return new TranslationSegmentState(
        startTranslationIndex,
        translationElementIndex,
        startTranslation,
        endTranslation,
        segmentLength,
        segmentProgress);
  }

  private int findNextTranslationTargetIndex(int startIndex) {
    for (int i = Math.max(startIndex, 0); i < pathElementsWithConstraints.size(); i++) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        return i;
      }
    }
    return -1;
  }

  private int findPreviousTranslationTargetIndex(int startIndex) {
    for (int i = Math.min(startIndex, pathElementsWithConstraints.size() - 1); i >= 0; i--) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        return i;
      }
    }
    return -1;
  }

  private Translation2d getTranslationAtIndex(int translationIndex) {
    if (translationIndex >= 0 && translationIndex < pathElementsWithConstraints.size() &&
        pathElementsWithConstraints.get(translationIndex).getFirst() instanceof TranslationTarget) {
      return ((TranslationTarget) pathElementsWithConstraints.get(translationIndex).getFirst()).translation();
    }
    return pathInitStartPose.getTranslation();
  }

  private double calculateRemainingPathDistance() {
    Translation2d previousTranslation = poseSupplier.get().getTranslation();
    double remainingDistance = 0;
    for (int i = translationElementIndex; i < pathElementsWithConstraints.size(); i++) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        remainingDistance += previousTranslation.getDistance(
            ((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation());
        previousTranslation = ((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation();
      }
    }
    return remainingDistance;
  }

  private record CrossTrack(Translation2d closestPoint, double errorMeters, Translation2d leftNormal) {
  }

  private CrossTrack calculateCrossTrack(Pose2d pose, TranslationSegmentState segment) {
    Translation2d start = segment.startTranslation();
    if (segment.isDegenerate()) {
      return new CrossTrack(start, 0, new Translation2d());
    }
    Translation2d delta = segment.endTranslation().minus(start);
    Translation2d normal = new Translation2d(-delta.getY(), delta.getX()).div(segment.segmentLength());
    Translation2d offset = pose.getTranslation().minus(start);
    double error = offset.getX() * normal.getX() + offset.getY() * normal.getY();

    Translation2d closest = pose.getTranslation().minus(normal.times(error));
    return new CrossTrack(closest, error, normal);
  }

  private double calculateSegmentProjectionT(
      Translation2d segmentStart,
      Translation2d segmentEnd,
      Translation2d point) {
    double dx = segmentEnd.getX() - segmentStart.getX();
    double dy = segmentEnd.getY() - segmentStart.getY();
    double segmentLengthSquared = dx * dx + dy * dy;
    if (segmentLengthSquared < SEGMENT_EPSILON) {
      return 0.0;
    }

    double dxPoint = point.getX() - segmentStart.getX();
    double dyPoint = point.getY() - segmentStart.getY();
    double t = (dxPoint * dx + dyPoint * dy) / segmentLengthSquared;
    return Math.max(0.0, Math.min(1.0, t));
  }

  private void processEventTriggers(Pose2d currentPose) {
    while (eventTriggerElementIndex < pathElementsWithConstraints.size()) {
      PathElement element = pathElementsWithConstraints.get(eventTriggerElementIndex).getFirst();
      if (!(element instanceof EventTrigger)) {
        eventTriggerElementIndex++;
        continue;
      }
      if (firedEventTriggerIndices.contains(eventTriggerElementIndex)) {
        eventTriggerElementIndex++;
        continue;
      }
      if (!isEventTriggerTRatioReached(eventTriggerElementIndex, currentPose)) {
        break;
      }
      EventTrigger trigger = (EventTrigger) element;
      Runnable action = eventTriggerRegistry.get(trigger.libKey());
      if (action != null) {
        action.run();
      } else {
        logger.warning("FollowPath: Unregistered event trigger key: " + trigger.libKey());
      }
      firedEventTriggerIndices.add(eventTriggerElementIndex);
      firedEventTriggerCount++;
      eventTriggerElementIndex++;
    }
  }

  private boolean isEventTriggerTRatioReached(int eventIndex, Pose2d currentPose) {
    if (eventIndex >= pathElementsWithConstraints.size() ||
        !(pathElementsWithConstraints.get(eventIndex).getFirst() instanceof EventTrigger)) {
      return false;
    }
    if (isEventTriggerNextSegment(eventIndex)) {
      return false;
    }
    if (isEventTriggerPreviousSegment(eventIndex)) {
      return true;
    }

    Translation2d translationA = null;
    Translation2d translationB = null;
    for (int i = eventIndex - 1; i >= 0; i--) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        translationA = ((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation();
        break;
      }
    }
    for (int i = eventIndex + 1; i < pathElementsWithConstraints.size(); i++) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        translationB = ((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation();
        break;
      }
    }
    if (translationA == null || translationB == null) {
      logger.warning("FollowPath: Missing translation bounds for event trigger at index " + eventIndex);
      return false;
    }

    double segmentLength = translationA.getDistance(translationB);
    if (segmentLength < SEGMENT_EPSILON) {
      return true;
    }

    double segmentProgress = calculateSegmentProjectionT(
        translationA,
        translationB,
        currentPose.getTranslation());

    double targetTRatio = ((EventTrigger) pathElementsWithConstraints.get(eventIndex).getFirst()).t_ratio();
    return segmentProgress >= targetTRatio;
  }

  private boolean isEventTriggerPreviousSegment(int eventIndex) {
    if (eventIndex > translationElementIndex) {
      return false;
    }
    for (int i = eventIndex; i < translationElementIndex; i++) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        return true;
      }
    }
    return false;
  }

  private boolean isEventTriggerNextSegment(int eventIndex) {
    return eventIndex > translationElementIndex;
  }

  private boolean isFinished() {
    if (!path.isValid()) {
      logger.log(java.util.logging.Level.WARNING, "FollowPath: Path invalid - finishing early");
      return true;
    }

    boolean isLastRotationElement = rotationElementIndex == NO_ACTIVE_ROTATION_INDEX;
    if (!isLastRotationElement) {
      isLastRotationElement = true;
      for (int i = rotationElementIndex + 1; i < pathElementsWithConstraints.size(); i++) {
        if (pathElementsWithConstraints.get(i).getFirst() instanceof RotationTarget) {
          isLastRotationElement = false;
          break;
        }
      }
    }
    boolean isLastTranslationElement = true;
    for (int i = translationElementIndex + 1; i < pathElementsWithConstraints.size(); i++) {
      if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
        isLastTranslationElement = false;
        break;
      }
    }
    boolean translationAtSetpoint = translationController.atSetpoint();
    boolean rotationAtSetpoint = Math.abs(currentRotationTargetRad.minus(poseSupplier.get().getRotation())
        .getRadians()) < Math.toRadians(path.getEndRotationToleranceDeg());
    boolean finished = isLastRotationElement && isLastTranslationElement &&
        translationAtSetpoint &&
        rotationAtSetpoint;

    logBoolean("FollowPath/finished", finished);
    logBoolean("FollowPath/finishedIsLastRotationElement", isLastRotationElement);
    logBoolean("FollowPath/finishedIsLastTranslationElement", isLastTranslationElement);
    logBoolean("FollowPath/finishedTranslationAtSetpoint", translationAtSetpoint);
    logBoolean("FollowPath/finishedRotationAtSetpoint", rotationAtSetpoint);
    return finished;
  }

  public int getCurrentRotationElementIndex() {
    return rotationElementIndex;
  }

  public int getCurrentTranslationElementIndex() {
    return translationElementIndex;
  }

  public double getRemainingPathDistanceMeters() {
    if (!path.isValid() ||
        pathElementsWithConstraints.isEmpty() ||
        !isTranslationTargetAt(translationElementIndex)) {
      return 0.0;
    }
    return calculateRemainingPathDistance();
  }

}
