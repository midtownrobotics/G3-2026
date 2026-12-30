package frc.robot;

import org.wpilib.system.RobotController;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

public final class PortRuntime {
  private PortRuntime() {}
  public static void enabled() {
    HAL.initialize();
    RobotController.setTimeSource(RobotController::getMonotonicTime);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    org.wpilib.driverstation.RobotState.observeUserProgramStarting();
    refresh();
  }
  public static void refresh() { DriverStationSim.notifyNewData(); }
}
