package choreo.util;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

public class ChoreoAlert {

  public static Alert alert(String name, Level level) {
    return alert(name, name, level);
  }

  public static Alert alert(String name, String text, Level level) {
    return new Alert(name, text, level);
  }

  public static MultiAlert multiAlert(Function<List<String>, String> textGenerator, Level level) {
    return multiAlert(textGenerator.apply(List.of()), textGenerator, level);
  }

  public static MultiAlert multiAlert(
      String name, Function<List<String>, String> textGenerator, Level level) {
    return new MultiAlert(name, textGenerator, level);
  }

  public static class MultiAlert extends Alert {
    private final Function<List<String>, String> textGenerator;
    private final List<String> causes = new ArrayList<>();

    MultiAlert(Function<List<String>, String> textGenerator, Level level) {
      this(textGenerator.apply(List.of()), textGenerator, level);
    }

    MultiAlert(String name, Function<List<String>, String> textGenerator, Level level) {
      super(name, textGenerator.apply(List.of()), level);
      this.textGenerator = textGenerator;
    }

    public void addCause(String name) {
      causes.add(name);
      setText(textGenerator.apply(causes));
      set(true);
    }
  }

  private ChoreoAlert() {}

  public static final Alert allianceNotReady =
      ChoreoAlert.alert("Alliance used but not ready", Level.HIGH);
}
