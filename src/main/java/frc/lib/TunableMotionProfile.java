package frc.lib;

import java.util.function.Consumer;

public class TunableMotionProfile {
  private final LoggedTunableNumber m_cruiseVelocity;
  private final LoggedTunableNumber m_acceleration;
  private final LoggedTunableNumber m_jerk;

  public TunableMotionProfile(String key, MotionProfile defaults) {
    m_cruiseVelocity =
        new LoggedTunableNumber(key + "/MotionMagic/CruiseVelocityRotPerSec", defaults.cruiseVelocity());
    m_acceleration =
        new LoggedTunableNumber(key + "/MotionMagic/AccelerationRotPerSecSq", defaults.acceleration());
    m_jerk = new LoggedTunableNumber(key + "/MotionMagic/JerkRotPerSecCubed", defaults.jerk());
  }

  public MotionProfile get() {
    return new MotionProfile(m_cruiseVelocity.get(), m_acceleration.get(), m_jerk.get());
  }

  public void poll(int id, Consumer<MotionProfile> apply) {
    LoggedTunableNumber.ifChanged(
        id, () -> apply.accept(get()), m_cruiseVelocity, m_acceleration, m_jerk);
  }
}
