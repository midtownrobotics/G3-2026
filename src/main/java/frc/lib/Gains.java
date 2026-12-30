package frc.lib;

public record Gains(
    double kP, double kI, double kD, double kS, double kV, double kA, double kG) {

  public static final Gains kZero = new Gains(0, 0, 0, 0, 0, 0, 0);

  public Gains withKP(double kP) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }

  public Gains withKI(double kI) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }

  public Gains withKD(double kD) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }

  public Gains withKS(double kS) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }

  public Gains withKV(double kV) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }

  public Gains withKA(double kA) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }

  public Gains withKG(double kG) {
    return new Gains(kP, kI, kD, kS, kV, kA, kG);
  }
}
