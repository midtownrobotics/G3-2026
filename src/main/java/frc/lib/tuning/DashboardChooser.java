package frc.lib.tuning;

import java.util.function.Consumer;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableTable;
import org.wpilib.tunable.Tunables;

public final class DashboardChooser<T> implements ComplexTunable {
  private final Selectable<T> selectable = new Selectable<>();
  public DashboardChooser(String key) { Tunables.publish(key, this); }
  public void addDefaultOption(String name, T value) { selectable.addDefault(name, value); }
  public void addOption(String name, T value) { selectable.add(name, value); }
  public T get() { return selectable.getSelected(); }
  public void onChange(Consumer<T> callback) { selectable.onChange((key, value) -> callback.accept(value)); }
  @Override
  public void publishTunable(TunableTable table) { selectable.publishTunable(table); }
}
