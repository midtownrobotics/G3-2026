package choreo.trajectory;

import com.google.gson.JsonDeserializationContext;
import com.google.gson.JsonDeserializer;
import com.google.gson.JsonElement;
import com.google.gson.JsonParseException;
import java.lang.reflect.Type;

public class EventMarker {

  public static class Deserializer implements JsonDeserializer<EventMarker> {

    public Deserializer() {}

    public EventMarker deserialize(
        JsonElement json, Type typeOfT, JsonDeserializationContext context)
        throws JsonParseException {
      try {
        var targetTimestamp =
            json.getAsJsonObject()
                .get("from")
                .getAsJsonObject()
                .get("targetTimestamp")
                .getAsDouble();
        var offset =
            json.getAsJsonObject()
                .get("from")
                .getAsJsonObject()
                .get("offset")
                .getAsJsonObject()
                .get("val")
                .getAsDouble();
        var event = json.getAsJsonObject().get("name").getAsString();

        return new EventMarker(targetTimestamp + offset, event);
      } catch (IllegalStateException
          | UnsupportedOperationException
          | NullPointerException
          | NumberFormatException e) {
        return new EventMarker(-1, "");
      }
    }
  }

  public final double timestamp;

  public final String event;

  public EventMarker(double timestamp, String event) {
    this.timestamp = timestamp;
    this.event = event;
  }

  public EventMarker offsetBy(double timestampOffset) {
    return new EventMarker(timestamp + timestampOffset, event);
  }

  @Override
  public boolean equals(Object obj) {
    if (!(obj instanceof EventMarker)) {
      return false;
    }

    var other = (EventMarker) obj;
    return this.timestamp == other.timestamp && this.event.equals(other.event);
  }
}
