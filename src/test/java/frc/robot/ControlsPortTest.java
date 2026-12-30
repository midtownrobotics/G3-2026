package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.controls.TrimXboxControls;
import frc.robot.controls.XboxControls;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.XboxController.Axis;
import org.wpilib.driverstation.XboxController.Button;
import org.wpilib.simulation.DriverStationSim;

class ControlsPortTest {
  private XboxControls driver;
  private TrimXboxControls trim;

  @BeforeEach
  void setup() {
    PortRuntime.enabled();
    for (int port = 0; port < 2; port++) {
      DriverStationSim.setJoystickAxesMaximumIndex(port, 5);
      DriverStationSim.setJoystickAxesAvailable(port, (1 << 6) - 1);
      DriverStationSim.setJoystickButtonsMaximumIndex(port, 14);
      DriverStationSim.setJoystickButtonsAvailable(port, (1L << 15) - 1);
      for (int axis = 0; axis < 6; axis++) { DriverStationSim.setJoystickAxis(port, axis, 0); }
      for (int button = 0; button < 15; button++) { DriverStationSim.setJoystickButton(port, button, false); }
    }
    PortRuntime.refresh();
    driver = new XboxControls(0);
    trim = new TrimXboxControls(1);
  }

  private boolean read(org.wpilib.command2.button.Trigger trigger) {
    org.wpilib.command2.CommandScheduler.getInstance().getDefaultButtonLoop().poll();
    return trigger.getAsBoolean();
  }

  private void button(int port, Button button, boolean pressed) {
    DriverStationSim.setJoystickButton(port, button.value, pressed);
    PortRuntime.refresh();
  }

  private void axis(int port, Axis axis, double value) {
    DriverStationSim.setJoystickAxis(port, axis.value, value);
    PortRuntime.refresh();
  }

  @Test
  void joystickSignsAndSingleDeadbandMatchG3() {
    axis(0, Axis.LEFT_Y, -0.55);
    axis(0, Axis.LEFT_X, 0.55);
    axis(0, Axis.RIGHT_X, -0.55);
    assertEquals(0.5, driver.getDriveForward(), 1e-6);
    assertEquals(-0.5, driver.getDriveLeft(), 1e-6);
    assertEquals(0.5, driver.getDriveRotation(), 1e-6);
    axis(0, Axis.LEFT_Y, 0.09);
    assertEquals(0.0, driver.getDriveForward());
  }

  @Test
  void faceButtonsAndBumperModifiersMatchG3() {
    button(0, Button.A, true);
    assertTrue(read(driver.setpointShoot()));
    assertFalse(read(driver.defense()));
    button(0, Button.LEFT_BUMPER, true);
    assertFalse(read(driver.setpointShoot()));
    assertTrue(read(driver.defense()));
    assertTrue(read(driver.idle()));
    button(0, Button.A, false);
    button(0, Button.B, true);
    assertTrue(read(driver.zeroHood()));
    assertFalse(read(driver.feedFuel()));
    button(0, Button.LEFT_BUMPER, false);
    assertTrue(read(driver.feedFuel()));
    button(0, Button.B, false);
    button(0, Button.X, true);
    assertTrue(read(driver.setpointFeed()));
    button(0, Button.LEFT_BUMPER, true);
    assertTrue(read(driver.zeroIntake()));
    assertFalse(read(driver.setpointFeed()));
    button(0, Button.X, false);
    button(0, Button.Y, true);
    assertTrue(read(driver.fixedShooter()));
    assertFalse(read(driver.unjam()));
    button(0, Button.LEFT_BUMPER, false);
    assertTrue(read(driver.unjam()));
  }

  @Test
  void triggersShootModifierAndTogglesMatchG3() {
    axis(0, Axis.LEFT_TRIGGER, 0.6);
    assertTrue(read(driver.intake()));
    axis(0, Axis.RIGHT_TRIGGER, 0.6);
    assertTrue(read(driver.snowBlow()));
    button(0, Button.RIGHT_BUMPER, true);
    assertTrue(read(driver.shoot()));
    button(0, Button.LEFT_BUMPER, true);
    assertFalse(read(driver.shoot()));
    assertTrue(read(driver.disableShooting()));
    button(0, Button.MENU, true);
    assertTrue(read(driver.toggleShootOnTheMove()));
    button(0, Button.RIGHT_STICK, true);
    assertTrue(read(driver.wallAndBulldoze()));
  }

  @Test
  void dpadAndTrimUseTheSamePhysicalControls() {
    button(0, Button.DPAD_UP, true);
    assertTrue(read(driver.increaseFlywheelVelocity()));
    assertFalse(read(driver.increaseHoodAngle()));
    button(0, Button.DPAD_RIGHT, true);
    assertTrue(read(driver.increaseTurretAngle()));
    axis(1, Axis.RIGHT_TRIGGER, 0.6);
    assertTrue(read(trim.increaseFlywheelVelocity()));
    assertFalse(read(trim.decreaseFlywheelVelocity()));
    axis(1, Axis.LEFT_TRIGGER, 0.6);
    assertTrue(read(trim.decreaseFlywheelVelocity()));
    button(1, Button.DPAD_UP, true);
    assertTrue(read(trim.increaseHoodAngle()));
    button(1, Button.DPAD_DOWN, true);
    assertTrue(read(trim.decreaseHoodAngle()));
    button(1, Button.RIGHT_BUMPER, true);
    assertTrue(read(trim.increaseVelocityCompensation()));
    button(1, Button.LEFT_BUMPER, true);
    assertTrue(read(trim.decreaseVelocityCompensation()));
  }
}
