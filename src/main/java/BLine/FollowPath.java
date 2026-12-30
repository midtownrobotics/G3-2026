package BLine;

import org.wpilib.math.util.MathUtil;
import org.wpilib.util.Pair;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;
import BLine.Path.PathElement;
import BLine.Path.PathElementConstraint;
import BLine.Path.EventTrigger;
import BLine.Path.RotationTarget;
import BLine.Path.RotationTargetConstraint;
import BLine.Path.TranslationTarget;
import BLine.Path.TranslationTargetConstraint;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;

public class FollowPath extends Command {
    private static final java.util.logging.Logger logger = java.util.logging.Logger.getLogger(FollowPath.class.getName());

    private static final double SEGMENT_EPSILON = 1e-6;

    private static final double T_RATIO_EPSILON = 1e-9;

    private static final int NO_ACTIVE_ROTATION_INDEX = -1;

    private static Supplier<Double> timestampSupplier = Timer::getTimestamp;
    private static Consumer<Pair<String, Pose2d>> poseLoggingConsumer = value -> {};
    private static Consumer<Pair<String, Translation2d[]>> translationListLoggingConsumer = value -> {};
    private static Consumer<Pair<String, Double>> doubleLoggingConsumer = value -> {};
    private static Consumer<Pair<String, Boolean>> booleanLoggingConsumer = value -> {};
    private static final Map<String, Runnable> eventTriggerRegistry = new HashMap<>();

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
        registerEventTrigger(key, () -> CommandScheduler.getInstance().schedule(command));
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
        if (poseLoggingConsumer == null) { return; }
        FollowPath.poseLoggingConsumer = poseLoggingConsumer;
    }

    public static void setTranslationListLoggingConsumer(Consumer<Pair<String, Translation2d[]>> translationListLoggingConsumer) {
        if (translationListLoggingConsumer == null) { return; }
        FollowPath.translationListLoggingConsumer = translationListLoggingConsumer;
    }

    public static void setBooleanLoggingConsumer(Consumer<Pair<String, Boolean>> booleanLoggingConsumer) {
        if (booleanLoggingConsumer == null) { return; }
        FollowPath.booleanLoggingConsumer = booleanLoggingConsumer;
    }

    public static void setDoubleLoggingConsumer(Consumer<Pair<String, Double>> doubleLoggingConsumer) {
        if (doubleLoggingConsumer == null) { return; }
        FollowPath.doubleLoggingConsumer = doubleLoggingConsumer;
    }

    static void setTimestampSupplier(Supplier<Double> supplier) {
        timestampSupplier = supplier == null ? Timer::getTimestamp : supplier;
    }

    private final Path path;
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
    private double previousRotationElementTargetRad = 0;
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
        double segmentProgress
    ) {

        private boolean isDegenerate() {
            return segmentLength < SEGMENT_EPSILON;
        }
    }

    private record RotationSegmentBounds(
        int startTranslationIndex,
        int endTranslationIndex,
        Translation2d startTranslation,
        Translation2d endTranslation
    ) {}

    private record RotationSelection(
        int activeRotationIndex,
        int previousRotationIndex
    ) {}

    public static class Builder {
        private final Subsystem driveSubsystem;
        private final Supplier<Pose2d> poseSupplier;
        private final Supplier<ChassisVelocities> robotRelativeSpeedsSupplier;
        private final Consumer<ChassisVelocities> robotRelativeSpeedsConsumer;
        private final PIDController translationController;
        private final PIDController rotationController;
        private final PIDController crossTrackController;

        private Supplier<Boolean> shouldFlipPathSupplier = () -> false;
        private Supplier<Boolean> shouldMirrorPathSupplier = () -> false;
        private Consumer<Pose2d> poseResetConsumer = (pose) -> {};
        private boolean useTRatioBasedTranslationHandoffs = false;

        public Builder(
            Subsystem driveSubsystem,
            Supplier<Pose2d> poseSupplier,
            Supplier<ChassisVelocities> robotRelativeSpeedsSupplier,
            Consumer<ChassisVelocities> robotRelativeSpeedsConsumer,
            PIDController translationController,
            PIDController rotationController,
            PIDController crossTrackController
        ) {
            this.driveSubsystem = driveSubsystem;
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
                driveSubsystem,
                poseSupplier,
                robotRelativeSpeedsSupplier,
                robotRelativeSpeedsConsumer,
                shouldFlipPathSupplier,
                shouldMirrorPathSupplier,
                poseResetConsumer,
                useTRatioBasedTranslationHandoffs,
                translationController,
                rotationController,
                crossTrackController
            );
        }
    }

    private static boolean shouldFlipPath() {
        var alliance = org.wpilib.driverstation.MatchState.getAlliance();
        if (alliance.isPresent()) {
            return alliance.get() == org.wpilib.driverstation.Alliance.RED;
        }
        return false;
    }

    private FollowPath(
        Path path,
        Subsystem driveSubsystem,
        Supplier<Pose2d> poseSupplier,
        Supplier<ChassisVelocities> robotRelativeSpeedsSupplier,
        Consumer<ChassisVelocities> robotRelativeSpeedsConsumer,
        Supplier<Boolean> shouldFlipPathSupplier,
        Supplier<Boolean> shouldMirrorPathSupplier,
        Consumer<Pose2d> poseResetConsumer,
        boolean useTRatioBasedTranslationHandoffs,
        PIDController translationController,
        PIDController rotationController,
        PIDController crossTrackController
    ) {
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

        addRequirements(driveSubsystem);
    }

    @Override
    public void initialize() {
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
        lastSpeeds = frc.lib.MathKinematics.fromRobotRelative(robotRelativeSpeedsSupplier.get(), pathInitStartPose.getRotation());
        previousRotationElementTargetRad = pathInitStartPose.getRotation().getRadians();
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
        translationListLoggingConsumer.accept(new Pair<>("FollowPath/pathTranslations", pathTranslations.toArray(Translation2d[]::new)));
    }

    @Override
    public void execute() {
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
        if (translationElementIndex >= pathElementsWithConstraints.size() || !isTranslationTargetAt(translationElementIndex)) {
            logger.warning("FollowPath: Invalid translation target after handoff at index " + translationElementIndex);
            stopCommandedMotion();
            return;
        }

        TranslationSegmentState currentSegment = getCurrentTranslationSegmentState(currentPose);
        logDouble("FollowPath/currentSegmentLengthMeters", currentSegment.segmentLength());
        logDouble("FollowPath/currentSegmentProgress", currentSegment.segmentProgress());
        logBoolean("FollowPath/currentSegmentDegenerate", currentSegment.isDegenerate());

        int lastRotationElementIndex = rotationElementIndex;
        RotationSelection rotationSelection = selectRotationTarget(currentSegment);
        rotationElementIndex = rotationSelection.activeRotationIndex() >= 0
            ? rotationSelection.activeRotationIndex()
            : NO_ACTIVE_ROTATION_INDEX;

        if (rotationSelection.previousRotationIndex() >= 0 &&
            rotationSelection.previousRotationIndex() != previousRotationElementIndex &&
            pathElementsWithConstraints.get(rotationSelection.previousRotationIndex()).getFirst() instanceof RotationTarget) {
            previousRotationElementTargetRad = ((RotationTarget) pathElementsWithConstraints.get(rotationSelection.previousRotationIndex()).getFirst()).rotation().getRadians();
            previousRotationElementIndex = rotationSelection.previousRotationIndex();
            currentRotationTargetInitRad = currentPose.getRotation().getRadians();
        }
        if (lastRotationElementIndex != rotationElementIndex) {
            logDouble("FollowPath/rotationElementIndex", (double) rotationElementIndex);
        }
        logBoolean("FollowPath/rotationHasActiveTarget", rotationSelection.activeRotationIndex() >= 0);
        logDouble("FollowPath/rotationPreviousElementIndex", (double) rotationSelection.previousRotationIndex());

        processEventTriggers(currentPose);

        Translation2d targetTranslation = isTranslationTargetAt(translationElementIndex)
            ? ((TranslationTarget) pathElementsWithConstraints.get(translationElementIndex).getFirst()).translation()
            : currentPose.getTranslation();
        double remainingDistance = calculateRemainingPathDistance();
        double angleToTarget = Math.atan2(
            targetTranslation.getY() - currentPose.getTranslation().getY(),
            targetTranslation.getX() - currentPose.getTranslation().getX()
        );

        if (!(pathElementsWithConstraints.get(translationElementIndex).getSecond() instanceof TranslationTargetConstraint)) {
            logger.warning("FollowPath: Expected TranslationTargetConstraint at index " + translationElementIndex);
            stopCommandedMotion();
            return;
        }
        TranslationTargetConstraint translationConstraint = (TranslationTargetConstraint) pathElementsWithConstraints.get(translationElementIndex).getSecond();

        double translationControllerOutput = Math.clamp(-translationController.calculate(remainingDistance, 0), -translationConstraint.maxVelocityMetersPerSec(), translationConstraint.maxVelocityMetersPerSec());
        logDouble("FollowPath/translationControllerOutput", translationControllerOutput);

        cachedRemainingDistance = remainingDistance;
        double vx = translationControllerOutput * Math.cos(angleToTarget);
        double vy = translationControllerOutput * Math.sin(angleToTarget);

        double crossTrackError = calculateCrossTrackError();

        double crossTrackControllerOutput = -crossTrackController.calculate(crossTrackError, 0);
        logDouble("FollowPath/crossTrackControllerOutput", crossTrackControllerOutput);

        vx += crossTrackControllerOutput * Math.cos(angleToTarget - Math.PI / 2);
        vy += crossTrackControllerOutput * Math.sin(angleToTarget - Math.PI / 2);

        double targetRotationRad;
        RotationTargetConstraint rotationConstraint;

        if (rotationSelection.activeRotationIndex() >= 0 && isRotationTargetAt(rotationSelection.activeRotationIndex())) {

            RotationTarget currentRotationTarget = (RotationTarget) pathElementsWithConstraints.get(rotationSelection.activeRotationIndex()).getFirst();
            if (!(pathElementsWithConstraints.get(rotationSelection.activeRotationIndex()).getSecond() instanceof RotationTargetConstraint)) {
                logger.warning("FollowPath: Expected RotationTargetConstraint at index " + rotationElementIndex);
                stopCommandedMotion();
                return;
            }
            rotationConstraint = (RotationTargetConstraint) pathElementsWithConstraints.get(rotationSelection.activeRotationIndex()).getSecond();
            currentRotationTargetRad = currentRotationTarget.rotation();

            if (currentRotationTarget.profiledRotation()) {

                Translation2d rotationStart = rotationSelection.previousRotationIndex() < 0
                    ? pathInitStartPose.getTranslation()
                    : calculateRotationTargetTranslation(rotationSelection.previousRotationIndex());
                Translation2d rotationEnd = calculateRotationTargetTranslation(rotationSelection.activeRotationIndex());
                double rotationSegmentLength = rotationStart.getDistance(rotationEnd);

                double segmentProgress = rotationSegmentLength < SEGMENT_EPSILON
                    ? 1.0
                    : calculateSegmentProjectionT(rotationStart, rotationEnd, currentPose.getTranslation());

                double endTranslationTolerance = path.getEndTranslationToleranceMeters();
                if (rotationSegmentLength > SEGMENT_EPSILON && endTranslationTolerance > 0) {
                    double effectiveTolerance = Math.min(endTranslationTolerance, rotationSegmentLength);
                    double toleranceThreshold = 1.0 - (effectiveTolerance / rotationSegmentLength);
                    if (segmentProgress >= toleranceThreshold) {
                        segmentProgress = 1.0;
                    }
                }

                logDouble("FollowPath/segmentProgress", segmentProgress);

                double endRotation = currentRotationTarget.rotation().getRadians();

                double rotationDifference = MathUtil.angleModulus(endRotation - previousRotationElementTargetRad);

                targetRotationRad = previousRotationElementTargetRad + segmentProgress * rotationDifference;
            } else {
                targetRotationRad = MathUtil.angleModulus(currentRotationTarget.rotation().getRadians());
            }

        } else {

            targetRotationRad = previousRotationElementTargetRad;
            currentRotationTargetRad = new Rotation2d(targetRotationRad);
            rotationConstraint = new RotationTargetConstraint(
                    path.getDefaultGlobalConstraints().getMaxVelocityDegPerSec(),
                    path.getDefaultGlobalConstraints().getMaxAccelerationDegPerSec2()
                );
        }

        targetRotationRad = MathUtil.angleModulus(targetRotationRad);
        double omega = rotationController.calculate(currentPose.getRotation().getRadians(), targetRotationRad);

        ChassisVelocities targetSpeeds = new ChassisVelocities(vx, vy, omega);
        targetSpeeds = ChassisRateLimiter.limit(
            targetSpeeds,
            lastSpeeds,
            dt,
            translationConstraint.maxAccelerationMetersPerSec2(),
            Math.toRadians(rotationConstraint.maxAccelerationDegPerSec2()),
            translationConstraint.maxVelocityMetersPerSec(),
            Math.toRadians(rotationConstraint.maxVelocityDegPerSec())
        );

        robotRelativeSpeedsConsumer.accept(frc.lib.MathKinematics.fromFieldRelative(targetSpeeds, currentPose.getRotation()));

        lastSpeeds = targetSpeeds;

        if (logCounter++ % 3 == 0) {
            robotTranslations.add(currentPose.getTranslation());

            if (robotTranslations.size() > 300) {

                robotTranslations.subList(0, robotTranslations.size() - 250).clear();
            }

            translationListLoggingConsumer.accept(new Pair<>("FollowPath/robotTranslations", robotTranslations.toArray(Translation2d[]::new)));
        }

        logDouble("FollowPath/remainingPathDistanceMeters", cachedRemainingDistance);
        logDouble("FollowPath/translationElementIndex", (double) translationElementIndex);
        logDouble("FollowPath/rotationElementIndex", (double) rotationElementIndex);
        logDouble("FollowPath/targetRotationDeg", Math.toDegrees(targetRotationRad));
        logDouble("FollowPath/rotationControllerOutput", omega);
        logDouble("FollowPath/rotationErrorDeg", Math.toDegrees(currentRotationTargetRad.minus(currentPose.getRotation()).getRadians()));
        logDouble("FollowPath/currentRotationTargetInitRad", currentRotationTargetInitRad);
        logDouble("FollowPath/eventTriggerElementIndex", (double) eventTriggerElementIndex);
        logDouble("FollowPath/eventTriggersFiredCount", (double) firedEventTriggerCount);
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

    private boolean isRotationTargetAt(int index) {
        return index >= 0 &&
            index < pathElementsWithConstraints.size() &&
            pathElementsWithConstraints.get(index).getFirst() instanceof RotationTarget;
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

            TranslationTarget currentTranslationTarget = (TranslationTarget) pathElementsWithConstraints.get(translationElementIndex).getFirst();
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
        double handoffRadius
    ) {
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
                1.0
            );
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
            segmentProgress
        );
    }

    private RotationSelection selectRotationTarget(TranslationSegmentState currentSegment) {
        int previousRotationIndex = -1;
        int activeRotationIndex = -1;
        double maxTRatioOnCurrentSegment = getMaxTRatioOnSegment(currentSegment.endTranslationIndex());

        for (int i = 0; i < pathElementsWithConstraints.size(); i++) {
            if (!(pathElementsWithConstraints.get(i).getFirst() instanceof RotationTarget)) {
                continue;
            }

            RotationSegmentBounds bounds = getRotationSegmentBounds(i);
            if (bounds == null) {
                previousRotationIndex = i;
                continue;
            }

            if (bounds.endTranslationIndex() < currentSegment.endTranslationIndex()) {
                previousRotationIndex = i;
                continue;
            }

            if (bounds.endTranslationIndex() > currentSegment.endTranslationIndex()) {
                activeRotationIndex = i;
                break;
            }

            RotationTarget rotationTarget = (RotationTarget) pathElementsWithConstraints.get(i).getFirst();
            double targetTRatio = clampTRatio(rotationTarget.t_ratio());
            if (currentSegment.isDegenerate()) {
                if (targetTRatio + T_RATIO_EPSILON < maxTRatioOnCurrentSegment) {
                    previousRotationIndex = i;
                    continue;
                }
                activeRotationIndex = i;
                break;
            }

            if (targetTRatio <= currentSegment.segmentProgress() + T_RATIO_EPSILON) {
                previousRotationIndex = i;
                continue;
            }

            activeRotationIndex = i;
            break;
        }

        return new RotationSelection(activeRotationIndex, previousRotationIndex);
    }

    private double getMaxTRatioOnSegment(int segmentEndTranslationIndex) {
        double maxTRatio = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < pathElementsWithConstraints.size(); i++) {
            if (!(pathElementsWithConstraints.get(i).getFirst() instanceof RotationTarget)) {
                continue;
            }
            RotationSegmentBounds bounds = getRotationSegmentBounds(i);
            if (bounds == null || bounds.endTranslationIndex() != segmentEndTranslationIndex) {
                continue;
            }
            double clampedTRatio = clampTRatio(((RotationTarget) pathElementsWithConstraints.get(i).getFirst()).t_ratio());
            maxTRatio = Math.max(maxTRatio, clampedTRatio);
        }
        return maxTRatio;
    }

    private double clampTRatio(double tRatio) {
        return Math.max(0.0, Math.min(1.0, tRatio));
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
                    ((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation()
                );
                previousTranslation = ((TranslationTarget) pathElementsWithConstraints.get(i).getFirst()).translation();
            }
        }
        return remainingDistance;
    }

    private double calculateCrossTrackError() {
        Translation2d targetTranslation = ((TranslationTarget) pathElementsWithConstraints.get(translationElementIndex).getFirst()).translation();
        Translation2d prevTranslation = getCurrentTranslationSegmentStart();

        Pose2d currentPose = poseSupplier.get();
        Translation2d robotPosition = currentPose.getTranslation();

        Translation2d closestPoint = calculateProjectedPointOnSegment(prevTranslation, targetTranslation, robotPosition);

        double pathVectorX = targetTranslation.getX() - prevTranslation.getX();
        double pathVectorY = targetTranslation.getY() - prevTranslation.getY();
        double robotVectorX = robotPosition.getX() - prevTranslation.getX();
        double robotVectorY = robotPosition.getY() - prevTranslation.getY();

        double crossProduct = pathVectorX * robotVectorY - pathVectorY * robotVectorX;

        double signedError = robotPosition.getDistance(closestPoint);
        if (crossProduct < 0) {
            signedError = -signedError;
        }

        logPose("FollowPath/closestPoint", new Pose2d(closestPoint, currentPose.getRotation()));
        logDouble("FollowPath/crossTrackError", signedError);

        return signedError;
    }

    private double calculateSegmentProjectionT(
        Translation2d segmentStart,
        Translation2d segmentEnd,
        Translation2d point
    ) {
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

    private Translation2d calculateProjectedPointOnSegment(
        Translation2d segmentStart,
        Translation2d segmentEnd,
        Translation2d point
    ) {
        double t = calculateSegmentProjectionT(segmentStart, segmentEnd, point);
        double dx = segmentEnd.getX() - segmentStart.getX();
        double dy = segmentEnd.getY() - segmentStart.getY();
        return new Translation2d(
            segmentStart.getX() + t * dx,
            segmentStart.getY() + t * dy
        );
    }

    private Translation2d getCurrentTranslationSegmentStart() {
        int previousTranslationIndex = findPreviousTranslationTargetIndex(translationElementIndex - 1);
        return previousTranslationIndex >= 0
            ? getTranslationAtIndex(previousTranslationIndex)
            : pathInitStartPose.getTranslation();
    }

    private Translation2d calculateRotationTargetTranslation(int index) {
        if (index < 0 || index >= pathElementsWithConstraints.size() ||
            !(pathElementsWithConstraints.get(index).getFirst() instanceof RotationTarget)) {
            logger.warning("FollowPath: Invalid rotation target index: " + index);
            return new Translation2d();
        }

        RotationSegmentBounds bounds = getRotationSegmentBounds(index);
        if (bounds == null) {
            logger.warning("FollowPath: Missing translation bounds for rotation target at index " + index);
            return new Translation2d();
        }

        RotationTarget rotationTarget = (RotationTarget) pathElementsWithConstraints.get(index).getFirst();
        double tRatio = clampTRatio(rotationTarget.t_ratio());
        Translation2d pointOnSegment = new Translation2d(
            bounds.startTranslation().getX() + (bounds.endTranslation().getX() - bounds.startTranslation().getX()) * tRatio,
            bounds.startTranslation().getY() + (bounds.endTranslation().getY() - bounds.startTranslation().getY()) * tRatio
        );
        logPose("FollowPath/rotationTargetPose", new Pose2d(pointOnSegment, rotationTarget.rotation()));
        return pointOnSegment;
    }

    private RotationSegmentBounds getRotationSegmentBounds(int rotationIndex) {
        if (rotationIndex < 0 || rotationIndex >= pathElementsWithConstraints.size() ||
            !(pathElementsWithConstraints.get(rotationIndex).getFirst() instanceof RotationTarget)) {
            return null;
        }

        int startTranslationIndex = findPreviousTranslationTargetIndex(rotationIndex - 1);
        int endTranslationIndex = findNextTranslationTargetIndex(rotationIndex + 1);
        if (endTranslationIndex < 0) {
            return null;
        }

        Translation2d startTranslation = startTranslationIndex >= 0
            ? getTranslationAtIndex(startTranslationIndex)
            : pathInitStartPose.getTranslation();
        Translation2d endTranslation = getTranslationAtIndex(endTranslationIndex);
        return new RotationSegmentBounds(
            startTranslationIndex,
            endTranslationIndex,
            startTranslation,
            endTranslation
        );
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
        if (isEventTriggerNextSegment(eventIndex)) { return false; }
        if (isEventTriggerPreviousSegment(eventIndex)) { return true; }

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
            currentPose.getTranslation()
        );

        double targetTRatio = ((EventTrigger) pathElementsWithConstraints.get(eventIndex).getFirst()).t_ratio();
        return segmentProgress >= targetTRatio;
    }

    private boolean isEventTriggerPreviousSegment(int eventIndex) {
        if (eventIndex > translationElementIndex) { return false; }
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

    @Override
    public boolean isFinished() {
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
        for (int i = translationElementIndex+1; i < pathElementsWithConstraints.size(); i++) {
            if (pathElementsWithConstraints.get(i).getFirst() instanceof TranslationTarget) {
                isLastTranslationElement = false;
                break;
            }
        }
        boolean translationAtSetpoint = translationController.atSetpoint();
        boolean rotationAtSetpoint = Math.abs(currentRotationTargetRad.minus(poseSupplier.get().getRotation()).getRadians()) < Math.toRadians(path.getEndRotationToleranceDeg());
        boolean finished =
            isLastRotationElement && isLastTranslationElement &&
            translationAtSetpoint &&
            rotationAtSetpoint;

        logBoolean("FollowPath/finished", finished);
        logBoolean("FollowPath/finishedIsLastRotationElement", isLastRotationElement);
        logBoolean("FollowPath/finishedIsLastTranslationElement", isLastTranslationElement);
        logBoolean("FollowPath/finishedTranslationAtSetpoint", translationAtSetpoint);
        logBoolean("FollowPath/finishedRotationAtSetpoint", rotationAtSetpoint);
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        stopCommandedMotion();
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
