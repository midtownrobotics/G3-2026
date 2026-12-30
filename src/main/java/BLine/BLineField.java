package BLine;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.WeakHashMap;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;

public final class BLineField {
  private static final double POINT_EPSILON = 1e-6;
  private static final String AUTO_PATH_OBJECT_PREFIX = "BLinePath";
  private static final Map<Field2d, Map<Path, String>> AUTO_PATH_OBJECT_NAMES = Collections
      .synchronizedMap(new WeakHashMap<>());
  private static final Map<Field2d, Integer> AUTO_OBJECT_INDICES = Collections.synchronizedMap(new WeakHashMap<>());

  private BLineField() {
    throw new UnsupportedOperationException("BLineField is a utility class and cannot be instantiated");
  }

  public static String drawPath(Field2d field, Path path) {
    Objects.requireNonNull(field, "field cannot be null");
    Objects.requireNonNull(path, "path cannot be null");

    String objectName = getOrCreateAutoObjectName(field, path);
    return drawPath(field, objectName, path);
  }

  public static String drawPath(Field2d field, String objectName, Path path) {
    Objects.requireNonNull(field, "field cannot be null");
    Objects.requireNonNull(objectName, "objectName cannot be null");
    Objects.requireNonNull(path, "path cannot be null");

    String trajectoryObjectName = toTrajectoryObjectName(objectName);
    field.getObject(trajectoryObjectName).setPoses(toPoses(path.getTranslations()));
    return trajectoryObjectName;
  }

  private static String getOrCreateAutoObjectName(Field2d field, Path path) {
    synchronized (AUTO_PATH_OBJECT_NAMES) {
      Map<Path, String> fieldObjectNames = AUTO_PATH_OBJECT_NAMES.computeIfAbsent(field,
          ignored -> new WeakHashMap<>());
      String existingName = fieldObjectNames.get(path);
      if (existingName != null) {
        return existingName;
      }

      int nextIndex = AUTO_OBJECT_INDICES.getOrDefault(field, 0);
      String objectName = AUTO_PATH_OBJECT_PREFIX + nextIndex + "Trajectory";
      AUTO_OBJECT_INDICES.put(field, nextIndex + 1);
      fieldObjectNames.put(path, objectName);
      return objectName;
    }
  }

  private static List<Pose2d> toPoses(List<Translation2d> points) {
    List<Pose2d> poses = new ArrayList<>();
    if (points.isEmpty()) {
      return poses;
    }

    int n = points.size();
    Rotation2d previousRotation = Rotation2d.ZERO;
    for (int i = 0; i < n; i++) {
      Translation2d current = points.get(i);
      Translation2d next = findNextDistinctPoint(points, i);

      Rotation2d rotation = next == null
          ? previousRotation
          : new Rotation2d(next.getX() - current.getX(), next.getY() - current.getY());

      poses.add(new Pose2d(current, rotation));
      previousRotation = rotation;
    }

    return poses;
  }

  private static Translation2d findNextDistinctPoint(List<Translation2d> points, int currentIndex) {
    Translation2d current = points.get(currentIndex);
    for (int i = currentIndex + 1; i < points.size(); i++) {
      Translation2d candidate = points.get(i);
      if (current.getDistance(candidate) > POINT_EPSILON) {
        return candidate;
      }
    }
    return null;
  }

  private static String toTrajectoryObjectName(String objectName) {
    String trimmed = objectName.trim();
    if (trimmed.isEmpty()) {
      throw new IllegalArgumentException("objectName cannot be blank");
    }
    if (trimmed.toLowerCase(Locale.ROOT).endsWith("trajectory")) {
      return trimmed;
    }
    return trimmed + "Trajectory";
  }
}
