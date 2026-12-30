# G3 on WPILib 2027 with Commands v2

This port keeps the G3 2026 robot organization and command model. It uses the official 2027 Commands v2 vendordep, LoggedRobot and SubsystemBase. Driver and trim bindings are in Robot.java. Commands v3, coroutines, compatibility command helpers and operating modes are removed.

| Path under src/main/java/frc/robot | Purpose |
| --- | --- |
| Robot.java | Hardware construction, bindings, defaults and robot lifecycle |
| controls/XboxControls.java | Original driver button mappings and stick behavior |
| controls/TrimXboxControls.java | Original trim inputs on controller port 1 |
| commands/RobotCommands.java | Original robot actions and command composition |
| commands/DriveCommands.java | Driver input and aiming behavior |
| subsystems/ | Mechanisms and real/simulated hardware IO |
| sensors/ | Cameras, vision and vision calibration |
| AutoRoutines.java | Eight original autonomous routines and event bindings |
| RobotState.java, ShootingParameters.java | Original targeting and shot calculations |

The baseline is G3-2026 event-grits-pre-madtown at 86ce5a0. Constants and deploy assets are retained. Import and API adaptations cover the WPILib 2027 namespace, math types, driver station API, hardware APIs, logging and tunables. Xbox deadband is applied once. The 2026 REBUILT field retains the blue wall origin. The project uses Java 25, Gradle 9.4.1, GradleRIO 2027.1-1.0-beta, Phoenix 6 27.0.0-beta-1 and AdvantageKit 27.0.0-beta-1.

Choreo 2026.0.3 Commands v2 auto lifecycle source is adapted to the 2027 APIs. Its beta-compatible trajectory loading/math and chooser tunables are retained from the prior port. BLine FollowPath is based on the original v0.8.4 Commands v2 implementation with beta math imports. PhotonVision retains the prior Java API adaptation and Java time synchronization. The camera firmware protocol and optional native solvers still need hardware verification.

Build with the WPILib 2027 JDK and ./gradlew clean build. GradleRIO refuses projects whose path contains OneDrive. The FRC copy is in OneDrive and must be copied outside OneDrive to build or deploy. The identical verification copy for this change is C:/Users/johnr/Documents/Codex/2026-12-29/do/work/G3-v2-build.

The deployment target remains Systemcore for team 1648. The old roboRIO brownout override has no equivalent applied here. Desktop tests cover Commands v2 cancellation/defaults/disable/timeouts, both controllers, all trajectory assets, all eight routine constructions, calibration coordinates, time sync and robot startup across enables. Physical motion and complete autonomous runs have not been verified. This is a 2027 beta port, and a passing desktop build does not establish event readiness.
