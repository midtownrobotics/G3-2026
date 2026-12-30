package BLine;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Map;
import java.util.Optional;
import java.util.function.Consumer;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonParser;

import BLine.Path.EventTrigger;
import BLine.Path.PathElement;
import BLine.Path.RotationTarget;
import BLine.Path.TranslationTarget;
import BLine.Path.Waypoint;

public class JsonUtils {

  public static record ParsedPathComponents(
      ArrayList<PathElement> elements,
      Path.PathConstraints constraints,
      Path.DefaultGlobalConstraints defaultGlobalConstraints) {

    public Path toPath() {
      return new Path(elements, constraints, defaultGlobalConstraints);
    }
  }

  public static final File PROJECT_ROOT = resolveProjectRoot();

  private static final String[][] PATH_CONSTRAINT_KEY_ALIASES = {
      { "max_velocity_meters_per_sec" },
      { "max_acceleration_meters_per_sec2" },
      { "max_velocity_deg_per_sec" },
      { "max_acceleration_deg_per_sec2" },
      { "min_velocity_meters_per_sec" },
      { "min_velocity_deg_per_sec" },
      { "end_translation_tolerance_meters" },
      { "end_rotation_tolerance_deg" }
  };

  private static final String[][] GLOBAL_CONSTRAINT_KEY_ALIASES = {
      { "default_max_velocity_meters_per_sec", "max_velocity_meters_per_sec" },
      { "default_max_acceleration_meters_per_sec2", "max_acceleration_meters_per_sec2" },
      { "default_max_velocity_deg_per_sec", "max_velocity_deg_per_sec" },
      { "default_max_acceleration_deg_per_sec2", "max_acceleration_deg_per_sec2" },
      { "default_end_translation_tolerance_meters", "end_translation_tolerance_meters" },
      { "default_end_rotation_tolerance_deg", "end_rotation_tolerance_deg" },
      { "default_intermediate_handoff_radius_meters", "intermediate_handoff_radius_meters" }
  };

  private static final Path.DefaultGlobalConstraints FALLBACK_GLOBAL_CONSTRAINTS = new Path.DefaultGlobalConstraints(
      4.5, 7.0, 720.0, 1500.0, 0.03, 2.0, 0.2);

  private static File resolveProjectRoot() {
    try {
      return new File(Filesystem.getDeployDirectory(), "autos");
    } catch (Throwable ignored) {

      return new File("src/main/deploy/autos");
    }
  }

  public static Path loadPath(File autosDir, String pathFileName) {
    try {
      File pathFile = new File(new File(autosDir, "paths"), pathFileName);

      String fileContent;
      try (BufferedReader br = new BufferedReader(new FileReader(pathFile))) {
        StringBuilder sb = new StringBuilder();
        String line;
        while ((line = br.readLine()) != null) {
          sb.append(line);
        }
        fileContent = sb.toString();
      }

      JsonObject json = JsonParser.parseString(fileContent).getAsJsonObject();
      return buildPathFromJson(json, loadGlobalConstraints(autosDir));
    } catch (IOException | JsonParseException | IllegalStateException e) {
      throw new RuntimeException("Failed to load path from " + autosDir.getPath() + "/paths/" + pathFileName, e);
    }
  }

  public static Path loadPath(JsonObject json, Path.DefaultGlobalConstraints defaultGlobalConstraints) {
    return buildPathFromJson(json, defaultGlobalConstraints);
  }

  public static Path loadPath(String pathFileName) {
    return loadPath(PROJECT_ROOT, pathFileName);
  }

  public static Path loadPathFromJsonString(String pathJson, Path.DefaultGlobalConstraints defaultGlobalConstraints) {
    try {
      JsonObject json = JsonParser.parseString(pathJson).getAsJsonObject();
      return buildPathFromJson(json, defaultGlobalConstraints);
    } catch (JsonParseException | IllegalStateException e) {
      throw new RuntimeException("Failed to parse path JSON string", e);
    }
  }

  public static ParsedPathComponents parsePathComponents(JsonObject pathJson,
      Path.DefaultGlobalConstraints defaultGlobalConstraints) {
    ArrayList<PathElement> elements = parsePathElements(pathJson);
    Path.PathConstraints constraints = parsePathConstraints(pathJson);

    Path.DefaultGlobalConstraints globals = defaultGlobalConstraints;
    JsonObject globalsJson = getNestedObject(pathJson, "default_global_constraints");
    if (globalsJson != null) {
      globals = parseDefaultGlobalConstraints(globalsJson);
    } else if (globals == null) {
      globals = loadGlobalConstraints(PROJECT_ROOT);
    }

    return new ParsedPathComponents(elements, constraints, globals);
  }

  private static Path buildPathFromJson(JsonObject json, Path.DefaultGlobalConstraints defaultGlobalConstraints) {
    ArrayList<PathElement> elements = parsePathElements(json);

    Path.PathConstraints constraints = parsePathConstraints(json);

    Path.DefaultGlobalConstraints globals = defaultGlobalConstraints;

    JsonObject globalsJson = getNestedObject(json, "default_global_constraints");
    if (globalsJson != null) {
      globals = parseDefaultGlobalConstraints(globalsJson);
    } else if (globals == null) {
      globals = loadGlobalConstraints(PROJECT_ROOT);
    }

    return new Path(elements, constraints, globals);
  }

  private static ArrayList<PathElement> parsePathElements(JsonObject json) {
    ArrayList<PathElement> elements = new ArrayList<>();
    JsonElement pathElementsElement = json.get("path_elements");
    if (pathElementsElement == null || !pathElementsElement.isJsonArray()) {
      return elements;
    }
    JsonArray pathElementsJson = pathElementsElement.getAsJsonArray();

    for (JsonElement obj : pathElementsJson) {
      if (!obj.isJsonObject()) {
        continue;
      }
      JsonObject elementJson = obj.getAsJsonObject();
      String type = toStringValue(elementJson.get("type")).orElse(null);

      if ("translation".equals(type)) {
        double xMeters = requireDouble(elementJson.get("x_meters"), "x_meters");
        double yMeters = requireDouble(elementJson.get("y_meters"), "y_meters");
        Double handoff = toDouble(elementJson.get("intermediate_handoff_radius_meters")).orElse(null);

        elements.add(new TranslationTarget(
            new Translation2d(xMeters, yMeters),
            Optional.ofNullable(handoff)));
      } else if ("rotation".equals(type)) {
        double rotationRadians = requireDouble(elementJson.get("rotation_radians"), "rotation_radians");
        double tRatio = toDouble(elementJson.get("t_ratio")).orElse(0.5);
        boolean profiled = toBoolean(elementJson.get("profiled_rotation")).orElse(false);

        elements.add(new RotationTarget(
            Rotation2d.fromRadians(rotationRadians),
            tRatio,
            profiled));
      } else if ("event_trigger".equals(type)) {
        double tRatio = toDouble(elementJson.get("t_ratio")).orElse(0.5);
        String libKey = toStringValue(elementJson.get("lib_key")).orElse(null);
        if (libKey == null) {
          continue;
        }
        elements.add(new EventTrigger(tRatio, libKey));
      } else if ("waypoint".equals(type)) {
        JsonObject translationJson = getNestedObject(elementJson, "translation_target");
        if (translationJson == null) {
          continue;
        }
        double txMeters = requireDouble(translationJson.get("x_meters"), "x_meters");
        double tyMeters = requireDouble(translationJson.get("y_meters"), "y_meters");
        Double tHandoff = toDouble(translationJson.get("intermediate_handoff_radius_meters")).orElse(null);

        JsonObject rotationJson = getNestedObject(elementJson, "rotation_target");
        if (rotationJson == null) {
          continue;
        }
        double rotRadians = requireDouble(rotationJson.get("rotation_radians"), "rotation_radians");
        double rTRatio = toDouble(rotationJson.get("t_ratio")).orElse(0.5);
        boolean rProfiled = toBoolean(rotationJson.get("profiled_rotation")).orElse(false);

        TranslationTarget t = new TranslationTarget(
            new Translation2d(txMeters, tyMeters),
            Optional.ofNullable(tHandoff));
        RotationTarget r = new RotationTarget(
            Rotation2d.fromRadians(rotRadians),
            rTRatio,
            rProfiled);
        elements.add(new Waypoint(t, r));
      }
    }
    return elements;
  }

  private static Path.PathConstraints parsePathConstraints(JsonObject json) {
    Path.PathConstraints constraints = new Path.PathConstraints();
    JsonObject constraintsJson = getNestedObject(json, "constraints");
    if (constraintsJson == null) {
      constraintsJson = findBestObjectContainingKeys(json, PATH_CONSTRAINT_KEY_ALIASES);
    }

    parseConstraint(constraintsJson, json, "max_velocity_meters_per_sec", (val) -> {
      if (val.isPresent()) {
        constraints.setMaxVelocityMetersPerSec(val.get().toArray(new Path.RangedConstraint[0]));
      }
    });
    parseConstraint(constraintsJson, json, "max_acceleration_meters_per_sec2", (val) -> {
      if (val.isPresent()) {
        constraints.setMaxAccelerationMetersPerSec2(val.get().toArray(new Path.RangedConstraint[0]));
      }
    });
    parseConstraint(constraintsJson, json, "max_velocity_deg_per_sec", (val) -> {
      if (val.isPresent()) {
        constraints.setMaxVelocityDegPerSec(val.get().toArray(new Path.RangedConstraint[0]));
      }
    });
    parseConstraint(constraintsJson, json, "max_acceleration_deg_per_sec2", (val) -> {
      if (val.isPresent()) {
        constraints.setMaxAccelerationDegPerSec2(val.get().toArray(new Path.RangedConstraint[0]));
      }
    });
    parseConstraint(constraintsJson, json, "min_velocity_meters_per_sec", (val) -> {
      if (val.isPresent()) {
        constraints.setMinVelocityMetersPerSec(val.get().toArray(new Path.RangedConstraint[0]));
      }
    });
    parseConstraint(constraintsJson, json, "min_velocity_deg_per_sec", (val) -> {
      if (val.isPresent()) {
        constraints.setMinVelocityDegPerSec(val.get().toArray(new Path.RangedConstraint[0]));
      }
    });

    lookupValueByKeys(constraintsJson, json, "end_translation_tolerance_meters")
        .flatMap(JsonUtils::toDouble)
        .ifPresent(constraints::setEndTranslationToleranceMeters);
    lookupValueByKeys(constraintsJson, json, "end_rotation_tolerance_deg")
        .flatMap(JsonUtils::toDouble)
        .ifPresent(constraints::setEndRotationToleranceDeg);

    return constraints;
  }

  private static Path.DefaultGlobalConstraints parseDefaultGlobalConstraints(JsonObject json) {
    JsonObject constraintsJson = getNestedObject(json, "kinematic_constraints");
    if (constraintsJson == null) {
      constraintsJson = findBestObjectContainingKeys(json, GLOBAL_CONSTRAINT_KEY_ALIASES);
    }

    double dMaxVelMps = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_max_velocity_meters_per_sec",
        FALLBACK_GLOBAL_CONSTRAINTS.getMaxVelocityMetersPerSec(),
        "max_velocity_meters_per_sec");
    double dMaxAccMps2 = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_max_acceleration_meters_per_sec2",
        FALLBACK_GLOBAL_CONSTRAINTS.getMaxAccelerationMetersPerSec2(),
        "max_acceleration_meters_per_sec2");
    double dMaxVelDeg = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_max_velocity_deg_per_sec",
        FALLBACK_GLOBAL_CONSTRAINTS.getMaxVelocityDegPerSec(),
        "max_velocity_deg_per_sec");
    double dMaxAccDeg2 = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_max_acceleration_deg_per_sec2",
        FALLBACK_GLOBAL_CONSTRAINTS.getMaxAccelerationDegPerSec2(),
        "max_acceleration_deg_per_sec2");
    double endTransTol = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_end_translation_tolerance_meters",
        FALLBACK_GLOBAL_CONSTRAINTS.getEndTranslationToleranceMeters(),
        "end_translation_tolerance_meters");
    double endRotTolDeg = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_end_rotation_tolerance_deg",
        FALLBACK_GLOBAL_CONSTRAINTS.getEndRotationToleranceDeg(),
        "end_rotation_tolerance_deg");
    double handoffRadius = readDoubleConstraintValue(
        constraintsJson,
        json,
        "default_intermediate_handoff_radius_meters",
        FALLBACK_GLOBAL_CONSTRAINTS.getIntermediateHandoffRadiusMeters(),
        "intermediate_handoff_radius_meters");

    return new Path.DefaultGlobalConstraints(
        dMaxVelMps,
        dMaxAccMps2,
        dMaxVelDeg,
        dMaxAccDeg2,
        endTransTol,
        endRotTolDeg,
        handoffRadius);
  }

  private static void parseConstraint(
      JsonObject constraintsJson,
      JsonObject rootJson,
      String key,
      Consumer<Optional<ArrayList<Path.RangedConstraint>>> setter) {
    Optional<JsonElement> arrObj = lookupValueByKeys(constraintsJson, rootJson, key);
    if (arrObj.isEmpty() || !arrObj.get().isJsonArray()) {
      return;
    }
    JsonArray arr = arrObj.get().getAsJsonArray();
    if (arr.isEmpty()) {
      return;
    }

    ArrayList<Path.RangedConstraint> list = new ArrayList<>();
    for (JsonElement obj : arr) {
      if (!obj.isJsonObject()) {
        continue;
      }
      JsonObject rcJson = obj.getAsJsonObject();
      Optional<Double> value = toDouble(rcJson.get("value"));
      Optional<Integer> startOrdinal = toInt(rcJson.get("start_ordinal"));
      Optional<Integer> endOrdinal = toInt(rcJson.get("end_ordinal"));
      if (value.isEmpty() || startOrdinal.isEmpty() || endOrdinal.isEmpty()) {
        continue;
      }
      list.add(new Path.RangedConstraint(value.get(), startOrdinal.get(), endOrdinal.get()));
    }
    if (!list.isEmpty()) {
      setter.accept(Optional.of(list));
    }
  }

  public static Path.DefaultGlobalConstraints loadGlobalConstraints(File autosDir) {
    try {
      File config = new File(autosDir, "config.json");

      String fileContent;
      try (BufferedReader br = new BufferedReader(new FileReader(config))) {
        StringBuilder sb = new StringBuilder();
        String line;
        while ((line = br.readLine()) != null) {
          sb.append(line);
        }
        fileContent = sb.toString();
      }

      JsonObject json = JsonParser.parseString(fileContent).getAsJsonObject();
      return parseDefaultGlobalConstraints(json);
    } catch (IOException | JsonParseException | IllegalStateException e) {
      throw new RuntimeException("Failed to load global constraints from " + autosDir.getPath() + "/config.json", e);
    }
  }

  private static JsonObject getNestedObject(JsonObject json, String key) {
    if (json == null) {
      return null;
    }
    JsonElement val = json.get(key);
    return val != null && val.isJsonObject() ? val.getAsJsonObject() : null;
  }

  private static Optional<JsonElement> lookupValueByKeys(
      JsonObject preferredContainer,
      JsonObject rootJson,
      String... keys) {
    for (String key : keys) {
      Optional<JsonElement> preferred = lookupDirect(preferredContainer, key);
      if (preferred.isPresent()) {
        return preferred;
      }
    }
    for (String key : keys) {
      Optional<JsonElement> direct = lookupDirect(rootJson, key);
      if (direct.isPresent()) {
        return direct;
      }
    }
    for (String key : keys) {
      Optional<JsonElement> recursive = findFirstValueByKey(rootJson, key);
      if (recursive.isPresent()) {
        return recursive;
      }
    }
    return Optional.empty();
  }

  private static Optional<JsonElement> lookupDirect(JsonObject json, String key) {
    if (json == null || !json.has(key)) {
      return Optional.empty();
    }
    JsonElement value = json.get(key);
    return value == null || value.isJsonNull() ? Optional.empty() : Optional.of(value);
  }

  private static Optional<JsonElement> findFirstValueByKey(JsonElement node, String key) {
    if (node == null) {
      return Optional.empty();
    }
    if (node.isJsonObject()) {
      JsonObject obj = node.getAsJsonObject();
      Optional<JsonElement> direct = lookupDirect(obj, key);
      if (direct.isPresent()) {
        return direct;
      }
      for (Map.Entry<String, JsonElement> entry : obj.entrySet()) {
        Optional<JsonElement> found = findFirstValueByKey(entry.getValue(), key);
        if (found.isPresent()) {
          return found;
        }
      }
    } else if (node.isJsonArray()) {
      for (JsonElement child : node.getAsJsonArray()) {
        Optional<JsonElement> found = findFirstValueByKey(child, key);
        if (found.isPresent()) {
          return found;
        }
      }
    }
    return Optional.empty();
  }

  private static JsonObject findBestObjectContainingKeys(JsonObject rootJson, String[][] keyAliases) {
    ArrayList<JsonObject> objects = new ArrayList<>();
    collectJsonObjects(rootJson, objects);

    JsonObject best = null;
    int bestScore = 0;
    for (JsonObject candidate : objects) {
      int score = countMatchingKeys(candidate, keyAliases);
      if (score > bestScore) {
        bestScore = score;
        best = candidate;
      }
    }
    return best;
  }

  private static void collectJsonObjects(JsonElement node, ArrayList<JsonObject> out) {
    if (node == null) {
      return;
    }
    if (node.isJsonObject()) {
      JsonObject obj = node.getAsJsonObject();
      out.add(obj);
      for (Map.Entry<String, JsonElement> entry : obj.entrySet()) {
        collectJsonObjects(entry.getValue(), out);
      }
    } else if (node.isJsonArray()) {
      for (JsonElement child : node.getAsJsonArray()) {
        collectJsonObjects(child, out);
      }
    }
  }

  private static int countMatchingKeys(JsonObject json, String[][] keyAliases) {
    int score = 0;
    for (String[] aliases : keyAliases) {
      for (String alias : aliases) {
        if (lookupDirect(json, alias).isPresent()) {
          score++;
          break;
        }
      }
    }
    return score;
  }

  private static Optional<Double> toDouble(JsonElement value) {
    if (value == null || !value.isJsonPrimitive()) {
      return Optional.empty();
    }
    var primitive = value.getAsJsonPrimitive();
    if (primitive.isNumber()) {
      return Optional.of(primitive.getAsDouble());
    }
    if (primitive.isString()) {
      try {
        return Optional.of(Double.parseDouble(primitive.getAsString().trim()));
      } catch (NumberFormatException ignored) {
        return Optional.empty();
      }
    }
    return Optional.empty();
  }

  private static Optional<Integer> toInt(JsonElement value) {
    if (value == null || !value.isJsonPrimitive()) {
      return Optional.empty();
    }
    var primitive = value.getAsJsonPrimitive();
    if (primitive.isNumber()) {
      return Optional.of(primitive.getAsInt());
    }
    if (primitive.isString()) {
      try {
        return Optional.of(Integer.parseInt(primitive.getAsString().trim()));
      } catch (NumberFormatException ignored) {
        return Optional.empty();
      }
    }
    return Optional.empty();
  }

  private static Optional<Boolean> toBoolean(JsonElement value) {
    if (value == null || !value.isJsonPrimitive()) {
      return Optional.empty();
    }
    var primitive = value.getAsJsonPrimitive();
    return primitive.isBoolean() ? Optional.of(primitive.getAsBoolean()) : Optional.empty();
  }

  private static Optional<String> toStringValue(JsonElement value) {
    if (value == null || !value.isJsonPrimitive()) {
      return Optional.empty();
    }
    var primitive = value.getAsJsonPrimitive();
    return primitive.isString() ? Optional.of(primitive.getAsString()) : Optional.empty();
  }

  private static double requireDouble(JsonElement value, String key) {
    return toDouble(value).orElseThrow(
        () -> new JsonParseException("BLine JsonUtils: Missing or non-numeric required key '" + key + "'"));
  }

  private static double readDoubleConstraintValue(
      JsonObject preferredContainer,
      JsonObject rootJson,
      String primaryKey,
      double fallbackValue,
      String... aliases) {
    String[] keys = new String[aliases.length + 1];
    keys[0] = primaryKey;
    System.arraycopy(aliases, 0, keys, 1, aliases.length);

    Optional<JsonElement> raw = lookupValueByKeys(preferredContainer, rootJson, keys);
    if (raw.isEmpty()) {
      System.err.println(
          "BLine JsonUtils: Missing constraint key '" + primaryKey + "', using fallback value " + fallbackValue);
      return fallbackValue;
    }
    Optional<Double> parsed = toDouble(raw.get());
    if (parsed.isEmpty()) {
      System.err.println(
          "BLine JsonUtils: Constraint key '" + primaryKey + "' must be numeric, using fallback value "
              + fallbackValue);
      return fallbackValue;
    }
    return parsed.get();
  }

}
