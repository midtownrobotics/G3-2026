package BLine;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import java.util.logging.Level;
import java.util.logging.Logger;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

public class Path {
  private static final Logger logger = Logger.getLogger(Path.class.getName());

  public sealed interface PathElement permits Waypoint, TranslationTarget, RotationTarget, EventTrigger {

    public PathElement copy();
  }

  public sealed interface PathElementConstraint
      permits WaypointConstraint, TranslationTargetConstraint, RotationTargetConstraint {
  }

  public static record WaypointConstraint(
      double maxVelocityMetersPerSec,
      double maxAccelerationMetersPerSec2,
      double maxVelocityDegPerSec,
      double maxAccelerationDegPerSec2,
      double minVelocityMetersPerSec,
      double minVelocityDegPerSec) implements PathElementConstraint {
    public WaypointConstraint(
        double maxVelocityMetersPerSec,
        double maxAccelerationMetersPerSec2,
        double maxVelocityDegPerSec,
        double maxAccelerationDegPerSec2) {
      this(
          maxVelocityMetersPerSec,
          maxAccelerationMetersPerSec2,
          maxVelocityDegPerSec,
          maxAccelerationDegPerSec2,
          0.0,
          0.0);
    }
  }

  public static record TranslationTargetConstraint(
      double maxVelocityMetersPerSec,
      double maxAccelerationMetersPerSec2,
      double minVelocityMetersPerSec) implements PathElementConstraint {
    public TranslationTargetConstraint(
        double maxVelocityMetersPerSec,
        double maxAccelerationMetersPerSec2) {
      this(maxVelocityMetersPerSec, maxAccelerationMetersPerSec2, 0.0);
    }
  }

  public static record RotationTargetConstraint(
      double maxVelocityDegPerSec,
      double maxAccelerationDegPerSec2,
      double minVelocityDegPerSec) implements PathElementConstraint {
    public RotationTargetConstraint(
        double maxVelocityDegPerSec,
        double maxAccelerationDegPerSec2) {
      this(maxVelocityDegPerSec, maxAccelerationDegPerSec2, 0.0);
    }
  }

  public static record Waypoint(
      TranslationTarget translationTarget,
      RotationTarget rotationTarget) implements PathElement {

    public Waypoint copy() {
      return new Waypoint(translationTarget.copy(), rotationTarget.copy());
    }

    public Waypoint(Translation2d translation, double handoffRadius, Rotation2d rotation) {
      this(
          new TranslationTarget(translation, Optional.of(handoffRadius)),
          new RotationTarget(rotation, 1.0, true));
    }

    public Waypoint(Translation2d translation, double handoffRadius, Rotation2d rotation, boolean profiledRotation) {
      this(
          new TranslationTarget(translation, Optional.of(handoffRadius)),
          new RotationTarget(rotation, 1.0, profiledRotation));
    }

    public Waypoint(Translation2d translation, Rotation2d rotation) {
      this(
          new TranslationTarget(translation, Optional.empty()),
          new RotationTarget(rotation, 1.0, true));
    }

    public Waypoint(Translation2d translation, Rotation2d rotation, boolean profiledRotation) {
      this(
          new TranslationTarget(translation, Optional.empty()),
          new RotationTarget(rotation, 1.0, profiledRotation));
    }

    public Waypoint(Pose2d pose) {
      this(pose.getTranslation(), pose.getRotation());
    }

    public Waypoint(Pose2d pose, double handoffRadius) {
      this(pose.getTranslation(), handoffRadius, pose.getRotation());
    }

    public Waypoint(Pose2d pose, boolean profiledRotation) {
      this(pose.getTranslation(), pose.getRotation(), profiledRotation);
    }

    public Waypoint(Pose2d pose, double handoffRadius, boolean profiledRotation) {
      this(pose.getTranslation(), handoffRadius, pose.getRotation(), profiledRotation);
    }

    public Waypoint(double x, double y, Rotation2d rot) {
      this(new Translation2d(x, y), rot);
    }
  }

  public static record TranslationTarget(
      Translation2d translation,
      Optional<Double> intermediateHandoffRadiusMeters) implements PathElement {

    public TranslationTarget copy() {
      return new TranslationTarget(translation, intermediateHandoffRadiusMeters);
    }

    public TranslationTarget(Translation2d translation) {
      this(translation, Optional.empty());
    }

    public TranslationTarget(double x, double y) {
      this(new Translation2d(x, y));
    }

    public TranslationTarget(double x, double y, double handoffRadius) {
      this(new Translation2d(x, y), Optional.of(handoffRadius));
    }
  }

  public static record RotationTarget(
      Rotation2d rotation,
      double t_ratio,
      boolean profiledRotation) implements PathElement {

    public RotationTarget copy() {
      return new RotationTarget(rotation, t_ratio, profiledRotation);
    }

    public RotationTarget(Rotation2d rotation, double t_ratio) {
      this(rotation, t_ratio, true);
    }
  }

  public static record EventTrigger(
      double t_ratio,
      String libKey) implements PathElement {

    public EventTrigger copy() {
      return new EventTrigger(t_ratio, libKey);
    }
  }

  public static record RangedConstraint(
      double value,
      int startOrdinal,
      int endOrdinal) {
  }

  public static final class DefaultGlobalConstraints {
    private final double maxVelocityMetersPerSec;
    private final double maxAccelerationMetersPerSec2;
    private final double maxVelocityDegPerSec;
    private final double maxAccelerationDegPerSec2;
    private final double endTranslationToleranceMeters;
    private final double endRotationToleranceDeg;
    private final double intermediateHandoffRadiusMeters;

    public DefaultGlobalConstraints(
        double maxVelocityMetersPerSec,
        double maxAccelerationMetersPerSec2,
        double maxVelocityDegPerSec,
        double maxAccelerationDegPerSec2,
        double endTranslationToleranceMeters,
        double endRotationToleranceDeg,
        double intermediateHandoffRadiusMeters) {
      this.maxVelocityMetersPerSec = maxVelocityMetersPerSec;
      this.maxAccelerationMetersPerSec2 = maxAccelerationMetersPerSec2;
      this.maxVelocityDegPerSec = maxVelocityDegPerSec;
      this.maxAccelerationDegPerSec2 = maxAccelerationDegPerSec2;
      this.endTranslationToleranceMeters = endTranslationToleranceMeters;
      this.endRotationToleranceDeg = endRotationToleranceDeg;
      this.intermediateHandoffRadiusMeters = intermediateHandoffRadiusMeters;
    }

    public DefaultGlobalConstraints copy() {
      return new DefaultGlobalConstraints(
          maxVelocityMetersPerSec,
          maxAccelerationMetersPerSec2,
          maxVelocityDegPerSec,
          maxAccelerationDegPerSec2,
          endTranslationToleranceMeters,
          endRotationToleranceDeg,
          intermediateHandoffRadiusMeters);
    }

    public double getMaxVelocityMetersPerSec() {
      return maxVelocityMetersPerSec;
    }

    public double getMaxAccelerationMetersPerSec2() {
      return maxAccelerationMetersPerSec2;
    }

    public double getMaxVelocityDegPerSec() {
      return maxVelocityDegPerSec;
    }

    public double getMaxAccelerationDegPerSec2() {
      return maxAccelerationDegPerSec2;
    }

    public double getEndTranslationToleranceMeters() {
      return endTranslationToleranceMeters;
    }

    public double getEndRotationToleranceDeg() {
      return endRotationToleranceDeg;
    }

    public double getIntermediateHandoffRadiusMeters() {
      return intermediateHandoffRadiusMeters;
    }
  }

  public static final class PathConstraints {
    private Optional<ArrayList<RangedConstraint>> maxVelocityMetersPerSec = Optional.empty();
    private Optional<ArrayList<RangedConstraint>> maxAccelerationMetersPerSec2 = Optional.empty();
    private Optional<ArrayList<RangedConstraint>> maxVelocityDegPerSec = Optional.empty();
    private Optional<ArrayList<RangedConstraint>> maxAccelerationDegPerSec2 = Optional.empty();
    private Optional<ArrayList<RangedConstraint>> minVelocityMetersPerSec = Optional.empty();
    private Optional<ArrayList<RangedConstraint>> minVelocityDegPerSec = Optional.empty();
    private Optional<Double> endTranslationToleranceMeters = Optional.empty();
    private Optional<Double> endRotationToleranceDeg = Optional.empty();

    public PathConstraints() {
    }

    public PathConstraints setMaxVelocityMetersPerSec(double value) {
      ArrayList<RangedConstraint> list = new ArrayList<>();
      list.add(new RangedConstraint(value, 0, Integer.MAX_VALUE));
      this.maxVelocityMetersPerSec = Optional.of(list);
      return this;
    }

    public PathConstraints setMaxVelocityMetersPerSec(RangedConstraint... constraints) {
      this.maxVelocityMetersPerSec = Optional.of(new ArrayList<>(List.of(constraints)));
      return this;
    }

    public PathConstraints setMaxAccelerationMetersPerSec2(double value) {
      ArrayList<RangedConstraint> list = new ArrayList<>();
      list.add(new RangedConstraint(value, 0, Integer.MAX_VALUE));
      this.maxAccelerationMetersPerSec2 = Optional.of(list);
      return this;
    }

    public PathConstraints setMaxAccelerationMetersPerSec2(RangedConstraint... constraints) {
      this.maxAccelerationMetersPerSec2 = Optional.of(new ArrayList<>(List.of(constraints)));
      return this;
    }

    public PathConstraints setMaxVelocityDegPerSec(double value) {
      ArrayList<RangedConstraint> list = new ArrayList<>();
      list.add(new RangedConstraint(value, 0, Integer.MAX_VALUE));
      this.maxVelocityDegPerSec = Optional.of(list);
      return this;
    }

    public PathConstraints setMaxVelocityDegPerSec(RangedConstraint... constraints) {
      this.maxVelocityDegPerSec = Optional.of(new ArrayList<>(List.of(constraints)));
      return this;
    }

    public PathConstraints setMaxAccelerationDegPerSec2(double value) {
      ArrayList<RangedConstraint> list = new ArrayList<>();
      list.add(new RangedConstraint(value, 0, Integer.MAX_VALUE));
      this.maxAccelerationDegPerSec2 = Optional.of(list);
      return this;
    }

    public PathConstraints setMaxAccelerationDegPerSec2(RangedConstraint... constraints) {
      this.maxAccelerationDegPerSec2 = Optional.of(new ArrayList<>(List.of(constraints)));
      return this;
    }

    public PathConstraints setMinVelocityMetersPerSec(double value) {
      ArrayList<RangedConstraint> list = new ArrayList<>();
      list.add(new RangedConstraint(value, 0, Integer.MAX_VALUE));
      this.minVelocityMetersPerSec = Optional.of(list);
      return this;
    }

    public PathConstraints setMinVelocityMetersPerSec(RangedConstraint... constraints) {
      this.minVelocityMetersPerSec = Optional.of(new ArrayList<>(List.of(constraints)));
      return this;
    }

    public PathConstraints setMinVelocityDegPerSec(double value) {
      ArrayList<RangedConstraint> list = new ArrayList<>();
      list.add(new RangedConstraint(value, 0, Integer.MAX_VALUE));
      this.minVelocityDegPerSec = Optional.of(list);
      return this;
    }

    public PathConstraints setMinVelocityDegPerSec(RangedConstraint... constraints) {
      this.minVelocityDegPerSec = Optional.of(new ArrayList<>(List.of(constraints)));
      return this;
    }

    public PathConstraints setEndTranslationToleranceMeters(double value) {
      this.endTranslationToleranceMeters = Optional.of(value);
      return this;
    }

    public PathConstraints setEndRotationToleranceDeg(double value) {
      this.endRotationToleranceDeg = Optional.of(value);
      return this;
    }

    public Optional<ArrayList<RangedConstraint>> getMaxVelocityMetersPerSec() {
      return maxVelocityMetersPerSec.map(list -> new ArrayList<>(list));
    }

    public Optional<ArrayList<RangedConstraint>> getMaxAccelerationMetersPerSec2() {
      return maxAccelerationMetersPerSec2.map(list -> new ArrayList<>(list));
    }

    public Optional<ArrayList<RangedConstraint>> getMaxVelocityDegPerSec() {
      return maxVelocityDegPerSec.map(list -> new ArrayList<>(list));
    }

    public Optional<ArrayList<RangedConstraint>> getMaxAccelerationDegPerSec2() {
      return maxAccelerationDegPerSec2.map(list -> new ArrayList<>(list));
    }

    public Optional<ArrayList<RangedConstraint>> getMinVelocityMetersPerSec() {
      return minVelocityMetersPerSec.map(list -> new ArrayList<>(list));
    }

    public Optional<ArrayList<RangedConstraint>> getMinVelocityDegPerSec() {
      return minVelocityDegPerSec.map(list -> new ArrayList<>(list));
    }

    public Optional<Double> getEndTranslationToleranceMeters() {
      return endTranslationToleranceMeters;
    }

    public Optional<Double> getEndRotationToleranceDeg() {
      return endRotationToleranceDeg;
    }

    public PathConstraints copy() {
      PathConstraints c = new PathConstraints();
      if (maxVelocityMetersPerSec.isPresent())
        c.setMaxVelocityMetersPerSec(maxVelocityMetersPerSec.get().toArray(new RangedConstraint[0]));
      if (maxAccelerationMetersPerSec2.isPresent())
        c.setMaxAccelerationMetersPerSec2(maxAccelerationMetersPerSec2.get().toArray(new RangedConstraint[0]));
      if (maxVelocityDegPerSec.isPresent())
        c.setMaxVelocityDegPerSec(maxVelocityDegPerSec.get().toArray(new RangedConstraint[0]));
      if (maxAccelerationDegPerSec2.isPresent())
        c.setMaxAccelerationDegPerSec2(maxAccelerationDegPerSec2.get().toArray(new RangedConstraint[0]));
      if (minVelocityMetersPerSec.isPresent())
        c.setMinVelocityMetersPerSec(minVelocityMetersPerSec.get().toArray(new RangedConstraint[0]));
      if (minVelocityDegPerSec.isPresent())
        c.setMinVelocityDegPerSec(minVelocityDegPerSec.get().toArray(new RangedConstraint[0]));
      if (endTranslationToleranceMeters.isPresent())
        c.setEndTranslationToleranceMeters(endTranslationToleranceMeters.get());
      if (endRotationToleranceDeg.isPresent())
        c.setEndRotationToleranceDeg(endRotationToleranceDeg.get());
      return c;
    }
  }

  private List<PathElement> pathElements;
  private PathConstraints pathConstraints;
  private static DefaultGlobalConstraints defaultGlobalConstraints = null;
  private boolean flipped = false;
  private boolean isValid = true;

  public Path(List<PathElement> pathElements, PathConstraints constraints,
      DefaultGlobalConstraints defaultGlobalConstraints) {
    if (pathElements == null) {
      throw new IllegalArgumentException("pathElements cannot be null");
    }
    if (constraints == null) {
      constraints = new PathConstraints();
    }
    if (defaultGlobalConstraints == null) {
      try {
        defaultGlobalConstraints = JsonUtils.loadGlobalConstraints(JsonUtils.PROJECT_ROOT);
      } catch (RuntimeException e) {

        throw new RuntimeException("Failed to load default global constraints", e);
      }
    }

    this.pathElements = new ArrayList<>(pathElements);
    this.pathConstraints = constraints.copy();
    if (defaultGlobalConstraints != null) {
      Path.defaultGlobalConstraints = defaultGlobalConstraints.copy();
    }

    validatePathEndpoints();
  }

  public Path(PathElement... pathElements) {
    this(List.of(pathElements), null, Path.defaultGlobalConstraints);
  }

  public Path(PathConstraints constraints, PathElement... pathElements) {
    this(List.of(pathElements), constraints, Path.defaultGlobalConstraints);
  }

  public Path(PathElement[] pathElements, PathConstraints constraints,
      DefaultGlobalConstraints defaultGlobalConstraints) {
    this(List.of(pathElements), constraints, defaultGlobalConstraints);
  }

  public Path(List<PathElement> pathElements) {
    this(pathElements, null, Path.defaultGlobalConstraints);
  }

  public Path(List<PathElement> pathElements, PathConstraints constraints) {
    this(pathElements, constraints, Path.defaultGlobalConstraints);
  }

  public Path(File autosDir, String pathFileName) {
    Path loaded = JsonUtils.loadPath(autosDir, pathFileName + ".json");
    this.pathElements = loaded.pathElements;
    this.pathConstraints = loaded.pathConstraints;

    validatePathEndpoints();
  }

  public Path(String pathFileName) {
    this(JsonUtils.PROJECT_ROOT, pathFileName);
  }

  private void validatePathEndpoints() {
    if (pathElements.size() == 0) {
      isValid = false;
      logger.log(Level.WARNING, "Path validation failed: Path cannot be empty");
      return;
    }

    if (pathElements.size() == 1) {
      PathElement element = pathElements.get(0);
      if (element instanceof RotationTarget) {
        isValid = false;
        logger.log(Level.WARNING, "Path validation failed: Path cannot consist of a single rotation target");
      }
      return;
    }

    PathElement first = pathElements.get(0);
    PathElement last = pathElements.get(pathElements.size() - 1);

    boolean firstIsValid = first instanceof Waypoint || first instanceof TranslationTarget;
    boolean lastIsValid = last instanceof Waypoint || last instanceof TranslationTarget;

    if (!firstIsValid || !lastIsValid) {
      isValid = false;
      logger.log(Level.WARNING,
          "Path validation failed: First and last path elements must both be either Waypoints or TranslationTargets. " +
              "First element is: " + first.getClass().getSimpleName() + ", " +
              "Last element is: " + last.getClass().getSimpleName());
    }
  }

  public boolean isValid() {
    return isValid;
  }

  public DefaultGlobalConstraints getDefaultGlobalConstraints() {
    return defaultGlobalConstraints.copy();
  }

  public static void setDefaultGlobalConstraints(DefaultGlobalConstraints defaultGlobalConstraints) {
    if (defaultGlobalConstraints == null) {
      throw new IllegalArgumentException("defaultGlobalConstraints cannot be null");
    }
    Path.defaultGlobalConstraints = defaultGlobalConstraints.copy();
  }

  public PathConstraints getPathConstraints() {
    return pathConstraints.copy();
  }

  public void setPathConstraints(PathConstraints pathConstraints) {
    if (pathConstraints == null) {
      throw new IllegalArgumentException("pathConstraints cannot be null");
    }
    this.pathConstraints = pathConstraints.copy();
  }

  public double getEndTranslationToleranceMeters() {
    return pathConstraints.getEndTranslationToleranceMeters()
        .orElse(defaultGlobalConstraints.getEndTranslationToleranceMeters());
  }

  public double getEndRotationToleranceDeg() {
    return pathConstraints.getEndRotationToleranceDeg().orElse(defaultGlobalConstraints.getEndRotationToleranceDeg());
  }

  public Path addPathElement(PathElement pathElement) {
    pathElements.add(pathElement);
    return this;
  }

  public PathElement getElement(int index) {
    if (index >= 0 && index < pathElements.size()) {
      return pathElements.get(index);
    }
    throw new IndexOutOfBoundsException("Index out of range");
  }

  public void setElement(int index, PathElement element) {
    if (index >= 0 && index < pathElements.size()) {
      pathElements.set(index, element);
      return;
    }
    throw new IndexOutOfBoundsException("Index out of range");
  }

  public PathElement removeElement(int index) {
    if (index >= 0 && index < pathElements.size()) {
      return pathElements.remove(index);
    }
    throw new IndexOutOfBoundsException("Index out of range");
  }

  public Path reorderElements(List<Integer> newOrder) {
    if (newOrder.size() != pathElements.size()) {
      throw new IllegalArgumentException("New order must match elements length");
    }
    List<PathElement> reordered = new ArrayList<>(pathElements.size());
    for (int i : newOrder) {
      reordered.add(pathElements.get(i));
    }
    this.pathElements = reordered;
    return this;
  }

  public List<PathElement> getPathElements() {
    return new ArrayList<>(pathElements);
  }

  public List<Translation2d> getTranslations() {
    List<Translation2d> translations = new ArrayList<>();
    if (!isValid()) {
      return translations;
    }

    for (PathElement element : pathElements) {
      if (element instanceof TranslationTarget translationTarget) {
        translations.add(translationTarget.translation());
      } else if (element instanceof Waypoint waypoint) {
        translations.add(waypoint.translationTarget().translation());
      }
    }
    return translations;
  }

  public void setPathElements(List<PathElement> pathElements) {
    if (pathElements == null) {
      throw new IllegalArgumentException("pathElements cannot be null");
    }
    this.pathElements = new ArrayList<>(pathElements);
  }

  private record ResolvedConstraintValue(double maxValue, double minValue) {
  }

  private Optional<Double> findRangedConstraintValue(
      Optional<ArrayList<RangedConstraint>> constraints,
      int ordinal) {
    if (constraints.isEmpty()) {
      return Optional.empty();
    }
    for (RangedConstraint constraint : constraints.get()) {
      if (constraint.startOrdinal() <= ordinal && constraint.endOrdinal() >= ordinal) {
        return Optional.of(constraint.value());
      }
    }
    return Optional.empty();
  }

  private ResolvedConstraintValue resolveConstraintValue(
      String label,
      int ordinal,
      Optional<ArrayList<RangedConstraint>> maxConstraints,
      Optional<ArrayList<RangedConstraint>> minConstraints,
      double globalMaxValue) {
    double maxValue = findRangedConstraintValue(maxConstraints, ordinal).orElse(globalMaxValue);
    double minValue = findRangedConstraintValue(minConstraints, ordinal).orElse(0.0);

    if (minValue > maxValue) {
      logger.log(
          Level.WARNING,
          "Path constraint conflict for {0} at ordinal {1}: minimum {2} exceeds maximum {3}; using global default {4} and disabling the minimum baseline",
          new Object[] { label, ordinal, minValue, maxValue, globalMaxValue });
      return new ResolvedConstraintValue(globalMaxValue, 0.0);
    }

    return new ResolvedConstraintValue(maxValue, minValue);
  }

  private double resolveMaxConstraintValue(
      Optional<ArrayList<RangedConstraint>> maxConstraints,
      int ordinal,
      double globalMaxValue) {
    return findRangedConstraintValue(maxConstraints, ordinal).orElse(globalMaxValue);
  }

  public List<Pair<PathElement, PathElementConstraint>> getPathElementsWithConstraints() {
    if (!isValid()) {
      return new ArrayList<>();
    }

    List<Pair<PathElement, PathElementConstraint>> elementsWithConstraints = new ArrayList<>();
    int translationOrdinal = 0;
    int rotationOrdinal = 0;
    for (PathElement element : pathElements) {
      if (element instanceof Waypoint) {
        ResolvedConstraintValue translationVelocity = resolveConstraintValue(
            "translation velocity",
            translationOrdinal,
            pathConstraints.getMaxVelocityMetersPerSec(),
            pathConstraints.getMinVelocityMetersPerSec(),
            defaultGlobalConstraints.getMaxVelocityMetersPerSec());
        double translationAcceleration = resolveMaxConstraintValue(
            pathConstraints.getMaxAccelerationMetersPerSec2(),
            translationOrdinal,
            defaultGlobalConstraints.getMaxAccelerationMetersPerSec2());
        ResolvedConstraintValue rotationVelocity = resolveConstraintValue(
            "rotation velocity",
            rotationOrdinal,
            pathConstraints.getMaxVelocityDegPerSec(),
            pathConstraints.getMinVelocityDegPerSec(),
            defaultGlobalConstraints.getMaxVelocityDegPerSec());
        double rotationAcceleration = resolveMaxConstraintValue(
            pathConstraints.getMaxAccelerationDegPerSec2(),
            rotationOrdinal,
            defaultGlobalConstraints.getMaxAccelerationDegPerSec2());

        elementsWithConstraints.add(
            new Pair<>(
                element,
                new WaypointConstraint(
                    translationVelocity.maxValue(),
                    translationAcceleration,
                    rotationVelocity.maxValue(),
                    rotationAcceleration,
                    translationVelocity.minValue(),
                    rotationVelocity.minValue())));
        translationOrdinal++;
        rotationOrdinal++;
      } else if (element instanceof TranslationTarget) {
        ResolvedConstraintValue translationVelocity = resolveConstraintValue(
            "translation velocity",
            translationOrdinal,
            pathConstraints.getMaxVelocityMetersPerSec(),
            pathConstraints.getMinVelocityMetersPerSec(),
            defaultGlobalConstraints.getMaxVelocityMetersPerSec());
        double translationAcceleration = resolveMaxConstraintValue(
            pathConstraints.getMaxAccelerationMetersPerSec2(),
            translationOrdinal,
            defaultGlobalConstraints.getMaxAccelerationMetersPerSec2());

        elementsWithConstraints.add(
            new Pair<>(
                element,
                new TranslationTargetConstraint(
                    translationVelocity.maxValue(),
                    translationAcceleration,
                    translationVelocity.minValue())));
        translationOrdinal++;
      } else if (element instanceof RotationTarget) {
        ResolvedConstraintValue rotationVelocity = resolveConstraintValue(
            "rotation velocity",
            rotationOrdinal,
            pathConstraints.getMaxVelocityDegPerSec(),
            pathConstraints.getMinVelocityDegPerSec(),
            defaultGlobalConstraints.getMaxVelocityDegPerSec());
        double rotationAcceleration = resolveMaxConstraintValue(
            pathConstraints.getMaxAccelerationDegPerSec2(),
            rotationOrdinal,
            defaultGlobalConstraints.getMaxAccelerationDegPerSec2());
        elementsWithConstraints.add(
            new Pair<>(
                element,
                new RotationTargetConstraint(
                    rotationVelocity.maxValue(),
                    rotationAcceleration,
                    rotationVelocity.minValue())));

        rotationOrdinal++;
      } else if (element instanceof EventTrigger) {
        elementsWithConstraints.add(new Pair<>(element, null));
      }
    }

    return elementsWithConstraints;
  }

  public List<Pair<PathElement, PathElementConstraint>> getPathElementsWithConstraintsNoWaypoints() {
    if (!isValid()) {
      return new ArrayList<>();
    }

    List<Pair<PathElement, PathElementConstraint>> elementsWithConstraints = getPathElementsWithConstraints();
    List<Pair<PathElement, PathElementConstraint>> out = new ArrayList<>();
    for (int i = 0; i < elementsWithConstraints.size(); i++) {
      PathElement element = elementsWithConstraints.get(i).getFirst();
      PathElementConstraint constraint = elementsWithConstraints.get(i).getSecond();
      if (element instanceof Waypoint) {
        TranslationTarget translationTarget = ((Waypoint) element).translationTarget();
        TranslationTargetConstraint translationTargetConstraint = new TranslationTargetConstraint(
            ((WaypointConstraint) constraint).maxVelocityMetersPerSec(),
            ((WaypointConstraint) constraint).maxAccelerationMetersPerSec2(),
            ((WaypointConstraint) constraint).minVelocityMetersPerSec());
        RotationTarget rotationTarget = ((Waypoint) element).rotationTarget();
        RotationTargetConstraint rotationTargetConstraint = new RotationTargetConstraint(
            ((WaypointConstraint) constraint).maxVelocityDegPerSec(),
            ((WaypointConstraint) constraint).maxAccelerationDegPerSec2(),
            ((WaypointConstraint) constraint).minVelocityDegPerSec());
        if (i == 0) {
          rotationTarget = new RotationTarget(
              rotationTarget.rotation(),
              0,
              rotationTarget.profiledRotation());

          out.add(new Pair<>(
              translationTarget,
              translationTargetConstraint));
          out.add(new Pair<>(
              rotationTarget,
              rotationTargetConstraint));
        } else {
          rotationTarget = new RotationTarget(
              rotationTarget.rotation(),
              1,
              rotationTarget.profiledRotation());
          out.add(new Pair<>(
              rotationTarget,
              rotationTargetConstraint));
          out.add(new Pair<>(
              translationTarget,
              translationTargetConstraint));
        }
      } else {
        out.add(elementsWithConstraints.get(i));
      }
    }
    return out;
  }

  public void flip() {
    if (!isValid()) {
      return;
    }

    if (flipped)
      return;

    FlippingUtil.FieldSymmetry previousSymmetryType = FlippingUtil.symmetryType;
    FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational;
    try {
      for (int i = 0; i < pathElements.size(); i++) {
        PathElement element = pathElements.get(i);
        if (element instanceof TranslationTarget) {
          pathElements.set(i, new TranslationTarget(
              FlippingUtil.flipFieldPosition(((TranslationTarget) element).translation()),
              ((TranslationTarget) element).intermediateHandoffRadiusMeters()));
        } else if (element instanceof RotationTarget) {
          pathElements.set(i, new RotationTarget(
              FlippingUtil.flipFieldRotation(((RotationTarget) element).rotation()),
              ((RotationTarget) element).t_ratio(),
              ((RotationTarget) element).profiledRotation()));
        } else if (element instanceof Waypoint) {
          pathElements.set(i, new Waypoint(
              new TranslationTarget(
                  FlippingUtil.flipFieldPosition(((Waypoint) element).translationTarget().translation()),
                  ((Waypoint) element).translationTarget().intermediateHandoffRadiusMeters()),
              new RotationTarget(
                  FlippingUtil.flipFieldRotation(((Waypoint) element).rotationTarget().rotation()),
                  ((Waypoint) element).rotationTarget().t_ratio(),
                  ((Waypoint) element).rotationTarget().profiledRotation())));
        } else if (element instanceof EventTrigger) {
          pathElements.set(i, new EventTrigger(
              ((EventTrigger) element).t_ratio(),
              ((EventTrigger) element).libKey()));
        }
      }
      flipped = true;
    } finally {
      FlippingUtil.symmetryType = previousSymmetryType;
    }
  }

  public void mirror() {
    if (!isValid()) {
      return;
    }

    List<PathElement> mirroredPathElements = new ArrayList<>(pathElements.size());
    for (PathElement element : pathElements) {
      if (element instanceof TranslationTarget translationTarget) {
        mirroredPathElements.add(new TranslationTarget(
            FlippingUtil.mirrorFieldPosition(translationTarget.translation()),
            translationTarget.intermediateHandoffRadiusMeters()));
      } else if (element instanceof RotationTarget rotationTarget) {
        mirroredPathElements.add(new RotationTarget(
            FlippingUtil.mirrorFieldRotation(rotationTarget.rotation()),
            rotationTarget.t_ratio(),
            rotationTarget.profiledRotation()));
      } else if (element instanceof Waypoint waypoint) {
        mirroredPathElements.add(new Waypoint(
            new TranslationTarget(
                FlippingUtil.mirrorFieldPosition(waypoint.translationTarget().translation()),
                waypoint.translationTarget().intermediateHandoffRadiusMeters()),
            new RotationTarget(
                FlippingUtil.mirrorFieldRotation(waypoint.rotationTarget().rotation()),
                waypoint.rotationTarget().t_ratio(),
                waypoint.rotationTarget().profiledRotation())));
      } else if (element instanceof EventTrigger eventTrigger) {
        mirroredPathElements.add(new EventTrigger(eventTrigger.t_ratio(), eventTrigger.libKey()));
      } else {
        mirroredPathElements.add(element.copy());
      }
    }
    pathElements = mirroredPathElements;
  }

  public void undoFlip() {
    if (!isValid()) {
      return;
    }

    if (!flipped)
      return;
    flipped = false;
    flip();
    flipped = false;
  }

  public Pose2d getStartPose() {
    return getStartPose(new Rotation2d());
  }

  public Pose2d getStartPose(Rotation2d fallbackRotation) {
    if (!isValid()) {
      throw new IllegalStateException("Path invalid - cannot compute start pose");
    }

    List<Pair<PathElement, PathElementConstraint>> elements = getPathElementsWithConstraintsNoWaypoints();
    if (elements.isEmpty()) {
      throw new IllegalStateException("Path must contain at least one element");
    }

    Translation2d resetTranslation = null;
    for (Pair<PathElement, PathElementConstraint> element : elements) {
      if (element.getFirst() instanceof TranslationTarget) {
        resetTranslation = ((TranslationTarget) element.getFirst()).translation();
        break;
      }
    }
    if (resetTranslation == null) {
      throw new IllegalStateException("Path must contain at least one translation target");
    }

    Rotation2d resetRotation = fallbackRotation;
    for (int i = 0; i < elements.size(); i++) {
      if (elements.get(i).getFirst() instanceof RotationTarget) {
        resetRotation = ((RotationTarget) elements.get(i).getFirst()).rotation();
        break;
      }
    }

    return new Pose2d(resetTranslation, resetRotation);
  }

  public Rotation2d getInitialModuleDirection() {
    return getInitialModuleDirection(this::getStartPose);
  }

  public Rotation2d getInitialModuleDirection(Rotation2d fallbackRotation) {
    return getInitialModuleDirection(() -> getStartPose(fallbackRotation));
  }

  public Rotation2d getInitialModuleDirection(Supplier<Pose2d> poseSupplier) {
    Pose2d robotPose = poseSupplier.get();

    if (!isValid()) {
      return new Rotation2d(0);
    }

    List<Pair<PathElement, PathElementConstraint>> pathElements = getPathElementsWithConstraintsNoWaypoints();
    List<TranslationTarget> translationTargets = new ArrayList<>();
    for (Pair<PathElement, PathElementConstraint> element : pathElements) {
      if (element.getFirst() instanceof TranslationTarget) {
        translationTargets.add((TranslationTarget) element.getFirst());
      }
    }

    if (translationTargets.isEmpty()) {
      return new Rotation2d(0);
    }

    if (translationTargets.size() == 1) {
      Translation2d target = translationTargets.get(0).translation();
      return robotPose.getRotation().minus(new Rotation2d(
          target.getX() - robotPose.getTranslation().getX(),
          target.getY() - robotPose.getTranslation().getY()));
    }

    for (TranslationTarget target : translationTargets) {
      double handoffRadius = target.intermediateHandoffRadiusMeters()
          .orElse(getDefaultGlobalConstraints().getIntermediateHandoffRadiusMeters());
      double distanceToTarget = robotPose.getTranslation().getDistance(target.translation());

      if (distanceToTarget > handoffRadius) {
        return robotPose.getRotation().minus(new Rotation2d(
            target.translation().getX() - robotPose.getTranslation().getX(),
            target.translation().getY() - robotPose.getTranslation().getY()));
      }
    }

    Translation2d lastTarget = translationTargets.get(translationTargets.size() - 1).translation();
    return robotPose.getRotation().minus(new Rotation2d(
        lastTarget.getX() - robotPose.getTranslation().getX(),
        lastTarget.getY() - robotPose.getTranslation().getY()));
  }

  public Path copy() {
    List<PathElement> deepCopiedElements = new ArrayList<>(pathElements.size());
    for (PathElement element : pathElements) {
      deepCopiedElements.add(element.copy());
    }
    Path copiedPath = new Path(deepCopiedElements, pathConstraints.copy(), defaultGlobalConstraints.copy());
    copiedPath.flipped = this.flipped;
    copiedPath.isValid = this.isValid;
    return copiedPath;
  }
}
