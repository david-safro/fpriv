package org.firstinspires.ftc.teamcode.robot;

import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficients;
import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficientsEx;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.interfaces.IDrive;
import org.firstinspires.ftc.teamcode.interfaces.IDrive.DriveMode;
import org.firstinspires.ftc.teamcode.opmodes.GetZeroValues;
import org.firstinspires.ftc.teamcode.robot.SwervePod;
import org.firstinspires.ftc.teamcode.robot.Vector;
import org.firstinspires.ftc.teamcode.wrappers.IMUWrapper;
import org.firstinspires.ftc.teamcode.wrappers.JoystickWrapper;

@Config
public class SwerveDrive implements IDrive {
  private SwervePod[] pods;
  private IMUWrapper imu;

  public static double kP = 0.005;
  public static double kD = 0.001;

  PIDCoefficients swervePid0 = new PIDCoefficients(kP, 0, kD);
  PIDCoefficients swervePid1 = new PIDCoefficients(kP, 0, kD);
  PIDCoefficients swervePid2 = new PIDCoefficients(kP, 0, kD);
  PIDCoefficients swervePid3 = new PIDCoefficients(kP, 0, kD);

  /**
   * Constructs a SwerveDrive with the specified pods.
   *
   * @param imu         The IMUWrapper used for orientation and heading.
   * @param pod0Offsets Offsets for the first pod (xOffset, yOffset).
   * @param pod1Offsets Offsets for the second pod (xOffset, yOffset).
   * @param pod2Offsets Offsets for the third pod (xOffset, yOffset).
   * @param pod3Offsets Offsets for the fourth pod (xOffset, yOffset).
   */
  public SwerveDrive(HardwareMap hardwareMap, IMUWrapper imu, double[] pod0Offsets, double[] pod1Offsets,
      double[] pod2Offsets, double[] pod3Offsets, Telemetry telemetry) {
    pods = new SwervePod[4];
    // ss = swerve servo, se = swerve encoder, sm = swerve motor
    pods[2] = new SwervePod("ss2", "se2", "sm2", hardwareMap, swervePid0, true, false,
        GetZeroValues.offset2, pod2Offsets, telemetry);
    pods[1] = new SwervePod("ss1", "se1", "sm1", hardwareMap, swervePid1, false, false,
        GetZeroValues.offset1, pod1Offsets, telemetry);
    pods[3] = new SwervePod("ss3", "se3", "sm3", hardwareMap, swervePid2, true, false,
        GetZeroValues.offset3, pod3Offsets, telemetry);
    pods[0] = new SwervePod("ss0", "se0", "sm0", hardwareMap, swervePid3, false, false,
        GetZeroValues.offset0, pod0Offsets, telemetry);
    this.imu = imu;
  }

  public SwerveDrive(HardwareMap hardwareMap, IMUWrapper imu, Telemetry telemetry) {
    this(hardwareMap, imu, new double[] { 174.5, -143.8745 }, new double[] { 174.5, 143.8745 },
        new double[] { -174.5, 143.8745 }, new double[] { -174.5, -143.8745 }, telemetry);
  }

  /*
   * public SwerveDrive(HardwareMap hardwareMap, IMUWrapper imu, Telemetry
   * telemetry) { this(hardwareMap,
   * imu, new double[] { 1, -1 }, new double[] { 1, 1 }, new double[] { -1, 1 },
   * new double[] { -1, -1 },
   * telemetry); }
   */
  @Override
  public void update(Telemetry telemetry, JoystickWrapper joystickWrapper, double speed,
      double rotSpeed) {
    updateRaw(telemetry, joystickWrapper.gamepad1GetLeftStickDown(),
        joystickWrapper.gamepad1GetLeftStickX(), joystickWrapper.gamepad1GetLeftStickY(),
        joystickWrapper.gamepad1GetRightStickX(), joystickWrapper.gamepad1GetRightStickY(), speed,
        rotSpeed);
  }

  public void updateRaw(Telemetry telemetry, boolean isLeftStickPressed, double leftStickX,
      double leftStickY, double rightStickX, double rightStickY, double speed, double rotSpeed) {
    double y = -leftStickY;
    double x = leftStickX;

    Vector rawTrans = new Vector(x, y);

    if (rawTrans.getMagnitude() > 1) {
      rawTrans = rawTrans.divide(rawTrans.getMagnitude());
    }

    boolean leftJoystickZero = rawTrans.getMagnitude() < 0.05;
    boolean rightJoystickZero = Math.abs(rightStickX) < 0.05;

    double rx = rightJoystickZero ? 0 : rightStickX * rotSpeed;

    Vector[] podVectors = new Vector[pods.length];

    for (int podNum = 0; podNum < pods.length; podNum++) {
      SwervePod pod = pods[podNum];

      Vector translation = leftJoystickZero ? new Vector(0, 0)
          : rawTrans.rotate(-imu.getHeadingRadians()).multiply(speed);
      telemetry.addData("IMU Heading", imu.getHeadingDegrees());
      Vector rotation = (new Vector(pod.getXOffset(), pod.getYOffset()));

      rotation = rotation.rotate(Math.PI / 2);

      rotation = rotation.divide(rotation.getMagnitude() == 0 ? 1 : rotation.getMagnitude()); // Normalize
      rotation = rotation.multiply(-rx);
      // input
      podVectors[podNum] = translation.add(rotation);
    }
    double maxMagnitude = 1;
    for (int i = 0; i < podVectors.length; i++) {
      maxMagnitude = Math.max(maxMagnitude, podVectors[i].getMagnitude());
    }
    if (maxMagnitude > 1) {
      maxMagnitude = 1;
    }
    for (int podNum = 0; podNum < pods.length; podNum++) {
      Vector finalVector = podVectors[podNum].divide(maxMagnitude); // Normalize vectors
      pods[podNum].move(2 * Math.PI - finalVector.getArgument(), finalVector.getMagnitude(),
          leftJoystickZero && rightJoystickZero);
    }
  }

  @Override
  public String getDriveModeName() {
    return "Swerve Drive";
  }

  @Override
  public DriveMode getDriveMode() {
    return DriveMode.SWERVE;
  }
}
