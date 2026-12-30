package BLine;

import org.wpilib.math.kinematics.ChassisVelocities;

public class ChassisRateLimiter {

  public static ChassisVelocities limit(
      ChassisVelocities desiredSpeeds,
      ChassisVelocities lastSpeeds,
      double dt,
      double maxTranslationalAccelerationMetersPerSec2,
      double maxAngularAccelerationRadiansPerSec2,
      double maxTranslationalVelocityMetersPerSec,
      double maxAngularVelocityRadiansPerSec) {
    double desiredVx = desiredSpeeds.vx;
    double desiredVy = desiredSpeeds.vy;
    double desiredOmega = desiredSpeeds.omega;

    if (maxTranslationalVelocityMetersPerSec > 0 && maxAngularVelocityRadiansPerSec > 0) {
      double desiredVelocity = Math.hypot(desiredVx, desiredVy);
      if (desiredVelocity > maxTranslationalVelocityMetersPerSec) {
        double scaleFactor = maxTranslationalVelocityMetersPerSec / desiredVelocity;
        desiredVx *= scaleFactor;
        desiredVy *= scaleFactor;
      }
      desiredOmega = Math.clamp(
          desiredOmega,
          -maxAngularVelocityRadiansPerSec,
          maxAngularVelocityRadiansPerSec);
    }

    if (dt <= 0) {
      return new ChassisVelocities(desiredVx, desiredVy, desiredOmega);
    }

    double desiredAcceleration = Math.hypot(
        desiredVx - lastSpeeds.vx,
        desiredVy - lastSpeeds.vy) / dt;

    double obtainableAcceleration = Math.clamp(
        desiredAcceleration,
        0,
        maxTranslationalAccelerationMetersPerSec2);

    double theta = Math.atan2(
        desiredVy - lastSpeeds.vy,
        desiredVx - lastSpeeds.vx);

    double desiredOmegaAcceleration = (desiredOmega - lastSpeeds.omega) / dt;

    double obtainableOmegaAcceleration = Math.clamp(
        desiredOmegaAcceleration,
        -maxAngularAccelerationRadiansPerSec2,
        maxAngularAccelerationRadiansPerSec2);

    return new ChassisVelocities(
        lastSpeeds.vx + Math.cos(theta) * obtainableAcceleration * dt,
        lastSpeeds.vy + Math.sin(theta) * obtainableAcceleration * dt,
        lastSpeeds.omega + obtainableOmegaAcceleration * dt);
  }
}
