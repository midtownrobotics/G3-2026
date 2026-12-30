package frc.lib.tuning;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

public final class LoggedBoolean {
  private final String key;
  private final TunableBoolean value;
  public LoggedBoolean(String key, boolean initial) {
    this.key = key;
    value = Tunables.addBoolean(key, initial);
  }
  public boolean get() {
    boolean current = value.get();
    Logger.recordOutput(key, current);
    return current;
  }
  public void set(boolean next) { value.set(next); }
}
