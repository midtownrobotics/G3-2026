package frc.lib.tuning;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public final class LoggedNumber {
  private final String key;
  private final TunableDouble value;
  public LoggedNumber(String key, double initial) {
    this.key = key;
    value = Tunables.addDouble(key, initial);
  }
  public double get() {
    double current = value.get();
    Logger.recordOutput(key, current);
    return current;
  }
  public void set(double next) { value.set(next); }
}
