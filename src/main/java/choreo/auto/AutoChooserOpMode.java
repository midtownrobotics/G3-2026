package choreo.auto;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;

public class AutoChooserOpMode implements OpMode {
  private final AutoChooser autoChooser;
  private Command autonomousCommand;

  public AutoChooserOpMode(AutoChooser autoChooser) {
    this.autoChooser = autoChooser;
  }

  @Override
  public void start() {
    autonomousCommand = autoChooser.selectedCommand();

    if (autonomousCommand != null) {
      Scheduler.getDefault().schedule(autonomousCommand);
    }
  }

  @Override
  public void end() {
    if (autonomousCommand != null) {
      Scheduler.getDefault().cancel(autonomousCommand);
    }
  }
}
