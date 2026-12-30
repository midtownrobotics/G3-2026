package frc.lib;

import java.util.function.Consumer;

public class TunableGains {
  private final LoggedTunableNumber m_kP;
  private final LoggedTunableNumber m_kI;
  private final LoggedTunableNumber m_kD;
  private final LoggedTunableNumber m_kS;
  private final LoggedTunableNumber m_kV;
  private final LoggedTunableNumber m_kA;
  private final LoggedTunableNumber m_kG;

  public TunableGains(String key, Gains defaults) {
    m_kP = new LoggedTunableNumber(key + "/Gains/kP", defaults.kP());
    m_kI = new LoggedTunableNumber(key + "/Gains/kI", defaults.kI());
    m_kD = new LoggedTunableNumber(key + "/Gains/kD", defaults.kD());
    m_kS = new LoggedTunableNumber(key + "/Gains/kS", defaults.kS());
    m_kV = new LoggedTunableNumber(key + "/Gains/kV", defaults.kV());
    m_kA = new LoggedTunableNumber(key + "/Gains/kA", defaults.kA());
    m_kG = new LoggedTunableNumber(key + "/Gains/kG", defaults.kG());
  }

  public Gains get() {
    return new Gains(
        m_kP.get(), m_kI.get(), m_kD.get(), m_kS.get(), m_kV.get(), m_kA.get(), m_kG.get());
  }

  public void poll(int id, Consumer<Gains> apply) {
    LoggedTunableNumber.ifChanged(
        id, () -> apply.accept(get()), m_kP, m_kI, m_kD, m_kS, m_kV, m_kA, m_kG);
  }
}
