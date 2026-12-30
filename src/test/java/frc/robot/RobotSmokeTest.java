package frc.robot;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import static org.junit.jupiter.api.Assertions.assertNotNull;

class RobotSmokeTest {
  @Test
  void completeRobotInitializesAndRunsDisabledInSimulation() throws Exception {
    HAL.initialize();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setDsAttached(true);
    PortRuntime.refresh();
    try (Robot robot = new Robot()) {
      var field = Robot.class.getDeclaredField("m_autoRoutines");
      field.setAccessible(true);
      var autos = (AutoRoutines) field.get(robot);
      assertNotNull(autos.MadtownLeft());
      assertNotNull(autos.MadtownRight());
      assertNotNull(autos.HubSwipeLeft());
      assertNotNull(autos.HubSwipeRight());
      assertNotNull(autos.copy1002left());
      assertNotNull(autos.copy1002right());
      assertNotNull(autos.match13Depot());
      assertNotNull(autos.rightHubCleanUp());
      for (int tick = 0; tick < 10; tick++) { robot.robotPeriodic(); }
    } finally {
      Scheduler.getDefault().cancelAll();
    }
  }
}
