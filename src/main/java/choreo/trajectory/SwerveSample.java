package choreo.trajectory;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoArrayUtil;
import java.nio.ByteBuffer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.util.struct.Struct;

public class SwerveSample implements TrajectorySample<SwerveSample> {
  private static final double[] EMPTY_MODULE_FORCES = new double[] {0, 0, 0, 0};

  public final double t;

  public final double x;

  public final double y;

  public final double heading;

  public final double vx;

  public final double vy;

  public final double omega;

  public final double ax;

  public final double ay;

  public final double alpha;

  private final double[] fx;

  private final double[] fy;

  public SwerveSample(
      double t,
      double x,
      double y,
      double heading,
      double vx,
      double vy,
      double omega,
      double ax,
      double ay,
      double alpha,
      double[] moduleForcesX,
      double[] moduleForcesY) {
    this.t = t;
    this.x = x;
    this.y = y;
    this.heading = heading;
    this.vx = vx;
    this.vy = vy;
    this.omega = omega;
    this.ax = ax;
    this.ay = ay;
    this.alpha = alpha;
    this.fx = moduleForcesX;
    this.fy = moduleForcesY;
  }

  public double[] moduleForcesX() {
    if (fx == null || fx.length != 4) {
      return EMPTY_MODULE_FORCES;
    }
    return fx;
  }

  public double[] moduleForcesY() {
    if (fy == null || fy.length != 4) {
      return EMPTY_MODULE_FORCES;
    }
    return fy;
  }

  @Override
  public double getTimestamp() {
    return t;
  }

  @Override
  public Pose2d getPose() {
    return new Pose2d(x, y, Rotation2d.fromRadians(heading));
  }

  @Override
  public ChassisVelocities getChassisVelocities() {
    return new ChassisVelocities(vx, vy, omega);
  }

  @Override
  public SwerveSample interpolate(SwerveSample endValue, double timestamp) {
    double scale = (timestamp - this.t) / (endValue.t - this.t);

    double[] interp_fx = new double[4];
    double[] interp_fy = new double[4];
    for (int i = 0; i < 4; ++i) {
      interp_fx[i] = MathUtil.lerp(this.moduleForcesX()[i], endValue.moduleForcesX()[i], scale);
      interp_fy[i] = MathUtil.lerp(this.moduleForcesY()[i], endValue.moduleForcesY()[i], scale);
    }

    double τ = timestamp - this.t;
    double τ2 = τ * τ;
    return new SwerveSample(
        timestamp,
        this.x + this.vx * τ + 0.5 * this.ax * τ2,
        this.y + this.vy * τ + 0.5 * this.ay * τ2,
        this.heading + this.omega * τ + 0.5 * this.alpha * τ2,
        this.vx + this.ax * τ,
        this.vy + this.ay * τ,
        this.omega + this.alpha * τ,
        this.ax,
        this.ay,
        this.alpha,
        interp_fx,
        interp_fy);
  }

  @Override
  public SwerveSample offsetBy(double timestampOffset) {
    return new SwerveSample(
        this.t + timestampOffset,
        this.x,
        this.y,
        this.heading,
        this.vx,
        this.vy,
        this.omega,
        this.ax,
        this.ay,
        this.alpha,
        this.moduleForcesX(),
        this.moduleForcesY());
  }

  @Override
  public SwerveSample flipped() {
    return ChoreoAllianceFlipUtil.flip(this);
  }

  @Override
  public SwerveSample mirrorX() {
    return ChoreoAllianceFlipUtil.getMirrorX().flip(this);
  }

  @Override
  public SwerveSample mirrorY() {
    return ChoreoAllianceFlipUtil.getMirrorY().flip(this);
  }

  @Override
  public SwerveSample rotateAround() {
    return ChoreoAllianceFlipUtil.getRotateAround().flip(this);
  }

  public static final Struct<SwerveSample> struct = new SwerveSampleStruct();

  private static final class SwerveSampleStruct implements Struct<SwerveSample> {
    @Override
    public Class<SwerveSample> getTypeClass() {
      return SwerveSample.class;
    }

    @Override
    public String getTypeName() {
      return "SwerveSample";
    }

    @Override
    public int getSize() {
      return Double.BYTES * 18;
    }

    @Override
    public String getSchema() {
      return "double timestamp;"
          + "Pose2d pose;"
          + "double vx;"
          + "double vy;"
          + "double omega;"
          + "double ax;"
          + "double ay;"
          + "double alpha;"
          + "double moduleForcesX[4];"
          + "double moduleForcesY[4];";
    }

    @Override
    public Struct<?>[] getNested() {
      return new Struct<?>[] {Pose2d.struct};
    }

    @Override
    public SwerveSample unpack(ByteBuffer bb) {
      return new SwerveSample(
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          bb.getDouble(),
          new double[] {bb.getDouble(), bb.getDouble(), bb.getDouble(), bb.getDouble()},
          new double[] {bb.getDouble(), bb.getDouble(), bb.getDouble(), bb.getDouble()});
    }

    @Override
    public void pack(ByteBuffer bb, SwerveSample value) {
      bb.putDouble(value.t);
      bb.putDouble(value.x);
      bb.putDouble(value.y);
      bb.putDouble(value.heading);
      bb.putDouble(value.vx);
      bb.putDouble(value.vy);
      bb.putDouble(value.omega);
      bb.putDouble(value.ax);
      bb.putDouble(value.ay);
      bb.putDouble(value.alpha);
      for (int i = 0; i < 4; ++i) {
        bb.putDouble(value.moduleForcesX()[i]);
      }
      for (int i = 0; i < 4; ++i) {
        bb.putDouble(value.moduleForcesY()[i]);
      }
    }
  }

  @Override
  public boolean equals(Object obj) {
    if (!(obj instanceof SwerveSample)) {
      return false;
    }

    var other = (SwerveSample) obj;
    return MathUtil.isNear(this.t, other.t, 1E-6)
        && MathUtil.isNear(this.x, other.x, 1E-6)
        && MathUtil.isNear(this.y, other.y, 1E-6)
        && MathUtil.isNear(this.heading, other.heading, 1E-6)
        && MathUtil.isNear(this.vx, other.vx, 1E-6)
        && MathUtil.isNear(this.vy, other.vy, 1E-6)
        && MathUtil.isNear(this.omega, other.omega, 1E-6)
        && MathUtil.isNear(this.ax, other.ax, 1E-6)
        && MathUtil.isNear(this.ay, other.ay, 1E-6)
        && MathUtil.isNear(this.alpha, other.alpha, 1E-6)
        && ChoreoArrayUtil.zipEquals(
            this.fx, other.fx, (a, b) -> MathUtil.isNear(a.doubleValue(), b.doubleValue(), 1E-6))
        && ChoreoArrayUtil.zipEquals(
            this.fy, other.fy, (a, b) -> MathUtil.isNear(a.doubleValue(), b.doubleValue(), 1E-6));
  }
}
