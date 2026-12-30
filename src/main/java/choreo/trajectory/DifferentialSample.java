package choreo.trajectory;

import choreo.util.ChoreoAllianceFlipUtil;
import java.nio.ByteBuffer;
import java.util.function.BiFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N6;
import org.wpilib.math.system.NumericalIntegration;
import org.wpilib.math.util.MathUtil;
import org.wpilib.util.struct.Struct;

public class DifferentialSample implements TrajectorySample<DifferentialSample> {

  public final double t;

  public final double x;

  public final double y;

  public final double heading;

  public final double vl;

  public final double vr;

  public final double omega;

  public final double al;

  public final double ar;

  public final double alpha;

  public final double fl;

  public final double fr;

  public DifferentialSample(
      double timestamp,
      double x,
      double y,
      double heading,
      double vl,
      double vr,
      double omega,
      double al,
      double ar,
      double alpha,
      double fl,
      double fr) {
    this.t = timestamp;
    this.x = x;
    this.y = y;
    this.heading = heading;
    this.vl = vl;
    this.vr = vr;
    this.omega = omega;
    this.al = al;
    this.ar = ar;
    this.alpha = alpha;
    this.fl = fl;
    this.fr = fr;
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
    return new ChassisVelocities((vl + vr) / 2, 0, omega);
  }

  @Override
  public DifferentialSample interpolate(DifferentialSample endValue, double timestamp) {
    double scale = (timestamp - this.t) / (endValue.t - this.t);

    Matrix<N6, N1> initialState = VecBuilder.fill(x, y, heading, vl, vr, omega);

    BiFunction<Matrix<N6, N1>, Matrix<N3, N1>, Matrix<N6, N1>> f =
        (state, input) -> {

          var θ = state.get(2, 0);
          var vl = state.get(3, 0);
          var vr = state.get(4, 0);
          var ω = state.get(5, 0);
          var al = input.get(0, 0);
          var ar = input.get(1, 0);
          var α = input.get(2, 0);
          var v = (vl + vr) / 2;
          return VecBuilder.fill(v * Math.cos(θ), v * Math.sin(θ), ω, al, ar, α);
        };

    double τ = timestamp - this.t;
    var sample = NumericalIntegration.rkdp(f, initialState, VecBuilder.fill(al, ar, alpha), τ);

    return new DifferentialSample(
        MathUtil.lerp(this.t, endValue.t, scale),
        sample.get(0, 0),
        sample.get(1, 0),
        sample.get(2, 0),
        sample.get(3, 0),
        sample.get(4, 0),
        sample.get(5, 0),
        this.al,
        this.ar,
        this.alpha,
        MathUtil.lerp(this.fl, endValue.fl, scale),
        MathUtil.lerp(this.fr, endValue.fr, scale));
  }

  public DifferentialSample flipped() {
    return ChoreoAllianceFlipUtil.getFlipper().flip(this);
  }

  @Override
  public DifferentialSample mirrorX() {
    return ChoreoAllianceFlipUtil.getMirrorX().flip(this);
  }

  @Override
  public DifferentialSample mirrorY() {
    return ChoreoAllianceFlipUtil.getMirrorY().flip(this);
  }

  @Override
  public DifferentialSample rotateAround() {
    return ChoreoAllianceFlipUtil.getRotateAround().flip(this);
  }

  public DifferentialSample offsetBy(double timestampOffset) {
    return new DifferentialSample(
        t + timestampOffset, x, y, heading, vl, vr, omega, al, ar, alpha, fl, fr);
  }

  public static final Struct<DifferentialSample> struct = new DifferentialSampleStruct();

  private static final class DifferentialSampleStruct implements Struct<DifferentialSample> {
    @Override
    public Class<DifferentialSample> getTypeClass() {
      return DifferentialSample.class;
    }

    @Override
    public String getTypeName() {
      return "DifferentialSample";
    }

    @Override
    public int getSize() {
      return Double.BYTES * 10;
    }

    @Override
    public String getSchema() {
      return "double timestamp;"
          + "Pose2d pose;"
          + "double vl;"
          + "double vr;"
          + "double omega;"
          + "double al;"
          + "double ar;"
          + "double alpha;"
          + "double fl;"
          + "double fr;";
    }

    @Override
    public Struct<?>[] getNested() {
      return new Struct<?>[] {Pose2d.struct};
    }

    @Override
    public DifferentialSample unpack(ByteBuffer bb) {
      return new DifferentialSample(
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
          bb.getDouble(),
          bb.getDouble());
    }

    @Override
    public void pack(ByteBuffer bb, DifferentialSample value) {
      bb.putDouble(value.t);
      bb.putDouble(value.x);
      bb.putDouble(value.y);
      bb.putDouble(value.heading);
      bb.putDouble(value.vl);
      bb.putDouble(value.vr);
      bb.putDouble(value.omega);
      bb.putDouble(value.al);
      bb.putDouble(value.ar);
      bb.putDouble(value.alpha);
      bb.putDouble(value.fl);
      bb.putDouble(value.fr);
    }
  }

  @Override
  public boolean equals(Object obj) {
    if (!(obj instanceof DifferentialSample)) {
      return false;
    }

    var other = (DifferentialSample) obj;
    return MathUtil.isNear(this.t, other.t, 1E-6)
        && MathUtil.isNear(this.x, other.x, 1E-6)
        && MathUtil.isNear(this.y, other.y, 1E-6)
        && MathUtil.isNear(this.heading, other.heading, 1E-6)
        && MathUtil.isNear(this.vl, other.vl, 1E-6)
        && MathUtil.isNear(this.vr, other.vr, 1E-6)
        && MathUtil.isNear(this.omega, other.omega, 1E-6)
        && MathUtil.isNear(this.al, other.al, 1E-6)
        && MathUtil.isNear(this.ar, other.ar, 1E-6)
        && MathUtil.isNear(this.alpha, other.alpha, 1E-6)
        && MathUtil.isNear(this.fl, other.fl, 1E-6)
        && MathUtil.isNear(this.fr, other.fr, 1E-6);
  }
}
