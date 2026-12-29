# 2027 testing setup

Branch: `2027-testing`, based on `event-grits-pre-madtown` at `86ce5a0`.

The project/build configuration now targets installed WPILib `2027.1-1.0-beta`, Java 25, Gradle 9.4.1, and Systemcore. Team number remains 1648. VS Code uses the installed 2027 JDK and debugger configuration.

Robot source, deploy assets, and vendor dependency files are unchanged. This is preparation for a later port, not a buildable 2027 robot conversion.

Validation: `gradlew.bat help --offline --console=plain` loads the 2027 GradleRIO plugin but stops because the existing WPILib-New-Commands vendor dependency does not declare a compatible 2027 `wpilibVersion`. Vendor dependencies must be replaced with supported 2027 releases during the port. Do not relabel the old vendor files as compatible.

Compilation was intentionally not run, so source-generating tasks did not run. Robot APIs, vendor libraries, and any remaining build-plugin compatibility work are deferred to the port.
