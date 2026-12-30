package frc.lib.vision;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;

public final class FieldLayouts {
  private FieldLayouts() {}
  public static Field loadLegacy(Path path) throws IOException {
    JsonObject json = JsonParser.parseString(Files.readString(path)).getAsJsonObject();
    ArrayList<FieldTag> tags = new ArrayList<>();
    for (var element : json.getAsJsonArray("tags")) {
      JsonObject tag = element.getAsJsonObject();
      JsonObject pose = tag.getAsJsonObject("pose");
      JsonObject xyz = pose.getAsJsonObject("translation");
      JsonObject q = pose.getAsJsonObject("rotation").getAsJsonObject("quaternion");
      tags.add(new FieldTag(tag.get("ID").getAsInt(), new Pose3d(
          xyz.get("x").getAsDouble(), xyz.get("y").getAsDouble(), xyz.get("z").getAsDouble(),
          new Rotation3d(new Quaternion(q.get("W").getAsDouble(), q.get("X").getAsDouble(),
              q.get("Y").getAsDouble(), q.get("Z").getAsDouble())))));
    }
    JsonObject size = json.getAsJsonObject("field");
    return new Field(path.getFileName().toString(), "2026", "Calibration", null,
        size.get("length").getAsDouble(), size.get("width").getAsDouble(), "frc", tags);
  }
}
