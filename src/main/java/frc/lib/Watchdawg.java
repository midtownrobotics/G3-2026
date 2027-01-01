package frc.lib;

import java.util.LinkedHashMap;
import java.util.Map;

import org.littletonrobotics.junction.Logger;

import org.wpilib.system.Timer;

public class Watchdawg {
  private static final String kSummaryPath = "Watchdog/_Summary/";

  private static record Epoch(double duration, long loop) {
  }

  private static final Map<String, Epoch> s_epochs = new LinkedHashMap<>();

  private static long s_loop = 0;
  private static double s_lastLoopStart = 0.0;
  private static double s_lastLoopEnd = 0.0;

  final String basePath;
  private double m_startTime;
  private double m_markTime;

  public Watchdawg(Class<?> clazz) {
    basePath = "Watchdog/" + clazz.getSimpleName() + "/";
    m_startTime = 0;
    m_markTime = 0;
  }

  public void start() {
    m_startTime = Timer.getTimestamp();
    m_markTime = m_startTime;
  }

  public void end(String epoch) {
    record(epoch, Timer.getTimestamp() - m_markTime);
  }

  public void lap(String epoch) {
    double now = Timer.getTimestamp();
    record(epoch, now - m_markTime);
    m_markTime = now;
  }

  public void total(String epoch) {
    record(epoch, Timer.getTimestamp() - m_startTime);
  }

  public void record(String epoch, double duration) {
    Logger.recordOutput(basePath + epoch, duration);
    s_epochs.put(basePath + epoch, new Epoch(duration, s_loop));
  }

  public static void newLoop() {
    double now = Timer.getTimestamp();
    s_loop++;

    if (s_lastLoopEnd > 0.0) {

      Logger.recordOutput(kSummaryPath + "frameworkOverhead", now - s_lastLoopEnd);
      Logger.recordOutput(kSummaryPath + "loopPeriod", now - s_lastLoopStart);
    }

    s_lastLoopStart = now;
  }

  public static void endLoop() {
    s_lastLoopEnd = Timer.getTimestamp();
  }

  public static double last(Class<?> clazz, String epoch) {
    Epoch entry = s_epochs.get("Watchdog/" + clazz.getSimpleName() + "/" + epoch);
    if (entry == null || entry.loop() != s_loop) {
      return 0.0;
    }
    return entry.duration();
  }

  public static double sumPeriodics(Class<?>... classes) {
    double sum = 0.0;
    for (Class<?> clazz : classes) {
      sum += last(clazz, "periodic");
    }
    return sum;
  }
}
