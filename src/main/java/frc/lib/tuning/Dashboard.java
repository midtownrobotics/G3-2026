package frc.lib.tuning;

import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.Tunables;

public final class Dashboard {
  private Dashboard() {}
  public static void putData(String key, ComplexTunable value) { Tunables.publish(key, value); }
}
