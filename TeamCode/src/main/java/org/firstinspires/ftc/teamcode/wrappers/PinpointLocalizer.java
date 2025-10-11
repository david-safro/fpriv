package org.firstinspires.ftc.teamcode.wrappers;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class PinpointLocalizer implements BaseIMU {

  private GoBildaPinpointDriver localizer;

  private double headingOffset = 0;

  public PinpointLocalizer(HardwareMap hardwareMap, double xOffset, double yOffset) {
    this.localizer = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
    localizer.setOffsets(xOffset, yOffset, DistanceUnit.MM);
    localizer.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    /*
     * Set the direction that each of the two odometry pods count. The X (forward)
     * pod should increase
     * when you move the robot forward. And the Y (strafe) pod should increase when
     * you move the robot to
     * the left.
     */
    localizer.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
        GoBildaPinpointDriver.EncoderDirection.REVERSED);

    resetPosition();

    setHeadingOffset(0);
  }

  public PinpointLocalizer(HardwareMap hardwareMap) {
    // TODO: tune offsets for robot defaults
    this(hardwareMap, 68, -0.005);
  }

  public void resetYaw() {
    localizer.recalibrateIMU();
  }

  public void resetPosition() {
    localizer.resetPosAndIMU();
  }

  public double getHeadingRadians() {
    return normalizeRadians(localizer.getPosition().getHeading(AngleUnit.RADIANS) + headingOffset);
  }

  public double getHeadingDegrees() {
    return localizer.getPosition().getHeading(AngleUnit.DEGREES);
  }

  /**
   * Sets a custom heading offset in radians.
   *
   * @param offsetRadians new offset to add to raw heading
   */
  public void setHeadingOffset(double offsetRadians) {
    this.headingOffset = offsetRadians;
  }

  /** Resets the heading offset back to the default PI/2 radians (90°). */
  public void resetHeadingOffset() {
    this.headingOffset = 0;
  }

  // Normalize angle to [-PI, PI]
  private double normalizeRadians(double angle) {
    while (angle <= -Math.PI)
      angle += 2 * Math.PI;
    while (angle > Math.PI)
      angle -= 2 * Math.PI;
    return angle;
  }

  // Normalize angle to [-180, 180]
  private double normalizeDegrees(double angle) {
    while (angle <= -180)
      angle += 360;
    while (angle > 180)
      angle -= 360;
    return angle;
  }

  public Pose2D getPose() {
    return localizer.getPosition();
  }

  public double getX() {
    return localizer.getPosition().getX(DistanceUnit.INCH);
  }

  public double getY() {
    return localizer.getPosition().getY(DistanceUnit.INCH);
  }

  public double getXVelocity() {
    return localizer.getVelX(DistanceUnit.INCH);
  }

  public double getYVelocity() {
    return localizer.getVelY(DistanceUnit.INCH);
  }

  public double getAngularVelocityRadians() {
    return localizer.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
  }

  public double getAngularVelocityDegrees() {
    return localizer.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
  }

  public void update() {
    localizer.update();
  }
}
