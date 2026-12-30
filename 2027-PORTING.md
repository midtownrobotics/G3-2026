# G3 on WPILib 2027

Open this directory in WPILib VS Code. The robot entry point and bindings are in `src/main/java/frc/robot/Robot.java`. Edit driver inputs in `controls/XboxControls.java`, operator inputs in `controls/TrimXboxControls.java`, mechanism sequences in `commands/RobotCommands.java`, and autonomous routines in `AutoRoutines.java` under that same robot directory.

## Build

Use the WPILib 2027 JDK 25 and run `.\gradlew.bat clean build` in PowerShell. Gradle 9.4.1 resolves GradleRIO 2027.1-1.0-beta, Phoenix 6 and AdvantageKit 27.0.0-beta-1. Only vendordeps is active. The 2026 descriptors are archived for comparison.

## Port details

The baseline is [G3 event-grits-pre-madtown](https://github.com/midtownrobotics/G3-2026/tree/86ce5a0). The port follows [FRC-27-Testing](https://github.com/hadley31/FRC-27-Testing/tree/a10df9d25a771d832210de54130e1e38cc0efc83) for Commands v3 and trajectory integration. The helpers in frc/lib/command run on the WPILib scheduler and use coroutines to wait, yield, and schedule child commands. Each deferred child owns its mechanisms. Xbox deadbands are applied once in G3. Field coordinates retain the blue wall origin and 2026 REBUILT assets.

## Hardware checks before driving

The deployment target is Systemcore for team 1648. Confirm CAN networks drive and mechs, device IDs, encoder offsets, mechanism limits and motor directions on the actual robot. The previous roboRIO brownout voltage override is omitted. Check power behavior on Systemcore. Verify both controllers and camera timestamps, targets and pose estimates before testing autonomous movement.

PhotonVision uses adapted Java sources from dev-v2027.0.0-alpha-2-67-g1f419c9d with Java UDP time sync. Confirm coprocessor protocol compatibility. Optional Photon native solvers are unverified. Desktop tests cover controller inputs, command lifecycle, trajectory loading, routine construction, field calibration, time sync and disabled robot startup. They do not exercise physical movement or full matches.
