package org.firstinspires.ftc.teamcode.wrappers;

public interface BaseIMU {
  public void resetYaw();

  public double getHeadingRadians();

  public double getHeadingDegrees();

  public void setHeadingOffset(double offsetRadians);

  public void resetHeadingOffset();
}
