# Third-party sources

Choreo auto lifecycle source comes from ChoreoLib-java 2026.0.3, downloaded from the official sleipnirgroup-mvn-release Maven repository. It is adapted for WPILib 2027 Commands v2. Trajectory math, loader adaptations and chooser tunable integration were retained from the prior beta port based on [FRC-27-Testing](https://github.com/hadley31/FRC-27-Testing/tree/a10df9d25a771d832210de54130e1e38cc0efc83). See licenses/Choreo-LICENSE.txt.

BLine FollowPath is adapted from [v0.8.4](https://github.com/edanliahovetsky/BLine-Lib/tree/v0.8.4). Other BLine math and geometry sources retain the prior beta adaptations. BLine includes PathPlanner FlippingUtil. See licenses/BLine-LICENSE.txt and licenses/PathPlanner-LICENSE.txt.

The org/photonvision Java sources come from [PhotonVision 1f419c9d](https://github.com/PhotonVision/photonvision/tree/1f419c9d). Changes include beta API migration and replacing server time synchronization with a Java implementation. See licenses/PhotonLib-LICENSE.txt (MIT), licenses/PhotonTargeting-LICENSE.txt (GPLv3) and licenses/Source-notices.txt for original notices mapped to source paths. The remaining license files cover AdvantageKit and FRC 6328 code.
