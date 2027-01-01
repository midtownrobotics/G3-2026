package frc.robot;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.driverstation.DriverStation;

public final class LoopToggles {
  private static final Map<String, LoopToggle> s_toggles = new LinkedHashMap<>();

  private static final Alert s_disabledAlert = new Alert("", Level.MEDIUM);

  public static final class LoopToggle {
    private final String m_name;
    private final TunableBoolean m_nt;
    private boolean m_latched = true;

    private LoopToggle(String name) {
      m_name = name;
      m_nt = Tunables.addBoolean("Toggles/Enabled/" + name, true);
    }

    public boolean get() {
      return m_latched;
    }

    public String getName() {
      return m_name;
    }
  }

  private LoopToggles() {
  }

  public static LoopToggle create(String name) {
    return s_toggles.computeIfAbsent(name, LoopToggle::new);
  }

  public static void periodic() {
    boolean canSample = org.wpilib.driverstation.RobotState.isDisabled();
    List<String> disabled = new ArrayList<>();

    for (LoopToggle toggle : s_toggles.values()) {
      if (canSample) {
        toggle.m_latched = toggle.m_nt.get();
      }

      Logger.recordOutput("Toggles/Latched/" + toggle.m_name, toggle.m_latched);

      if (!toggle.m_latched) {
        disabled.add(toggle.m_name);
      }
    }

    s_disabledAlert.setText("Loop toggles OFF: " + String.join(", ", disabled));
    s_disabledAlert.set(!disabled.isEmpty());
  }
}
