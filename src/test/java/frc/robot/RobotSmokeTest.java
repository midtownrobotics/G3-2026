package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.XboxController.Button;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

class RobotSmokeTest {
  private <T> T field(Robot robot, String name, Class<T> type) throws Exception {
    var field = Robot.class.getDeclaredField(name);
    field.setAccessible(true);
    return type.cast(field.get(robot));
  }

  @Test
  void robotLoadsG3RoutinesAndUsesOriginalBindingsAcrossEnables() throws Exception {
    HAL.initialize();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setDsAttached(true);
    PortRuntime.refresh();
    try (Robot robot = new Robot()) {
      AutoRoutines autos = field(robot, "m_autoRoutines", AutoRoutines.class);
      assertNotNull(autos.MadtownLeft());
      assertNotNull(autos.MadtownRight());
      assertNotNull(autos.HubSwipeLeft());
      assertNotNull(autos.HubSwipeRight());
      assertNotNull(autos.copy1002left());
      assertNotNull(autos.copy1002right());
      assertNotNull(autos.match13Depot());
      assertNotNull(autos.rightHubCleanUp());
      for(int i=0; i<10; i++) robot.robotPeriodic();
      DriverStationSim.setJoystickAxesMaximumIndex(0,5);
      DriverStationSim.setJoystickAxesAvailable(0,63);
      DriverStationSim.setJoystickButtonsMaximumIndex(0,14);
      DriverStationSim.setJoystickButtonsAvailable(0,32767);
      for(int i=0;i<15;i++) DriverStationSim.setJoystickButton(0,i,false);
      for(int i=0;i<6;i++) DriverStationSim.setJoystickAxis(0,i,0);
      RobotState state = field(robot, "m_state", RobotState.class);
      for(int run=0; run<2; run++) {
        PortRuntime.enabled();
        robot.teleopStart();
        robot.robotPeriodic();
        boolean before = state.isFixedTurretModeEnabled();
        press(robot,true);
        assertEquals(!before, state.isFixedTurretModeEnabled());
        press(robot,false);
        DriverStationSim.setEnabled(false);
        PortRuntime.refresh();
        robot.robotPeriodic();
      }
    } finally { CommandScheduler.getInstance().cancelAll(); }
  }

  private void press(Robot robot, boolean down) {
    DriverStationSim.setJoystickButton(0,Button.LEFT_BUMPER.value,down);
    DriverStationSim.setJoystickButton(0,Button.Y.value,down);
    PortRuntime.refresh();
    robot.robotPeriodic();
    robot.robotPeriodic();
  }
}
