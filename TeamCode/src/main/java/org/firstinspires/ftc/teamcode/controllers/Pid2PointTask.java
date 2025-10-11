package org.firstinspires.ftc.teamcode.controllers;

import com.ThermalEquilibrium.homeostasis.Controllers.Feedback.AngleController;
import com.ThermalEquilibrium.homeostasis.Controllers.Feedback.BasicPID;
import com.acmerobotics.dashboard.config.Config;
import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Config
public class Pid2PointTask extends RobotTaskImpl {
  Pid2PointListener _listener;
  BasicPID _xyPID;
  BasicPID _headingPIDInner;

  AngleController _headingPID;

  public static double xyKP = 0.01;
  public static double xyKD = 0.0;

  public static double headingKP = 0.01;
  public static double headingKD = 0.0;

  // custom PID coefficients
  public Pid2PointTask(PIDCoefficients xyPIDCoefficients, PIDCoefficients headingPIDCoefficients, Pid2PointListener _listener) {
    this._listener = _listener;
    _xyPID = new BasicPID(xyPIDCoefficients);
    _headingPIDInner = new BasicPID(headingPIDCoefficients);

    _headingPID = new AngleController(_headingPIDInner);
  }

  // defaule PID coefficients
  public Pid2PointTask(Pid2PointListener _listener) {
    this._listener = _listener;
    _xyPID = new BasicPID(new PIDCoefficients(xyKP, 0.0, xyKD));
    _headingPIDInner = new BasicPID(new PIDCoefficients(headingKP, 0.0, headingKD));

    _headingPID = new AngleController(_headingPIDInner);
  }



  boolean _hasStarted = false;

  @Override
  public void execute(Telemetry telemetry) {
    if (!_hasStarted)
      _hasStarted = true;
    if (!isComplete()) {
      double xError = _listener.getTargetPose().getX(DistanceUnit.INCH)
          - _listener.getCurrentPose().getX(DistanceUnit.INCH);
      double yError = _listener.getTargetPose().getY(DistanceUnit.INCH)
          - _listener.getCurrentPose().getY(DistanceUnit.INCH);

      double translationAngle = Math.atan2(xError, -yError);
      double xyError = Math.sqrt(xError * xError + yError * yError);

      double xyPower = _xyPID.calculate(0, -xyError);


      telemetry.addData("Target Heading inside execute loop", _listener.getTargetPose().getHeading(AngleUnit.RADIANS));
      telemetry.addData("Current Heading inside execute loop", _listener.getCurrentPose().getHeading(AngleUnit.RADIANS));
      double headingPower = -_headingPID.calculate(_listener.getTargetPose().getHeading(AngleUnit.RADIANS),
          _listener.getCurrentPose().getHeading(AngleUnit.RADIANS));//negative bc counterclockwise is positive

      // Clamp outputs to [-1, 1]

      xyPower = Range.clip(xyPower, 0, 1);
      headingPower = Range.clip(headingPower, -1, 1);



      double xPower = xyPower * Math.cos(translationAngle);
      double yPower = xyPower * Math.sin(translationAngle);
      yPower *= -1; //FLIP BECAUSE JOYSTICK Y IS FLIPPED

      telemetry.addData("xPower", xPower);
      telemetry.addData("yPower", yPower);
      telemetry.addData("headingPower", headingPower);

      _listener.execute(xPower, yPower, headingPower);
    }
  }

  @Override
  public boolean isBlocking() {
    return true; // Default blocking behavior
  }

  @Override
  public boolean isRunning() {
    if (isComplete()) {
      return false;
    } else {
      return hasStarted();
    }
  }

  @Override
  public boolean hasStarted() {
    return _hasStarted;
  }

  @Override
  public boolean isComplete() {
    if (!hasStarted()) {
      return false;
    }

    return Math.abs(_listener.getCurrentPose().getX(DistanceUnit.INCH) - _listener.getTargetPose().getX(DistanceUnit.INCH)) < _listener
        .getLateralTolerance()
        && Math.abs(_listener.getCurrentPose().getY(DistanceUnit.INCH) - _listener.getTargetPose().getY(DistanceUnit.INCH)) < _listener
            .getLateralTolerance()
        && Math.abs(_listener.getCurrentPose().getHeading(AngleUnit.RADIANS)
            - _listener.getTargetPose().getHeading(AngleUnit.RADIANS)) < _listener.getHeadingToleranceDegrees();
  }
}
