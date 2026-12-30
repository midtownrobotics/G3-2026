package frc.lib.command;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

public abstract class MechanismBase implements Mechanism {
  protected MechanismBase() { Scheduler.getDefault().addPeriodic(this::periodic); }
  public void periodic() {}
  public void simulationPeriodic() {}
  public Command run(Runnable action) { return Commands.run(action, this); }
  public Command runOnce(Runnable action) { return Commands.runOnce(action, this); }
  public Command startEnd(Runnable start, Runnable end) { return Commands.startEnd(start, end, this); }
  public Command runEnd(Runnable run, Runnable end) { return Commands.runEnd(run, end, this); }
}
