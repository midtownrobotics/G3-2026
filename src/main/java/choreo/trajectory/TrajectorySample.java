package choreo.trajectory;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.interpolation.Interpolatable;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.util.struct.StructSerializable;

public interface TrajectorySample<Self extends TrajectorySample<Self>>
    extends Interpolatable<Self>, StructSerializable {

  double getTimestamp();

  Pose2d getPose();

  ChassisVelocities getChassisVelocities();

  Self flipped();

  Self mirrorX();

  Self mirrorY();

  Self rotateAround();

  Self offsetBy(double timestampOffset);
}
