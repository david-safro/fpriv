package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.SwerveDrive;
import org.firstinspires.ftc.teamcode.wrappers.IMUWrapper;
import org.firstinspires.ftc.teamcode.wrappers.JoystickWrapper;

@TeleOp
public class SwerveDriveTest extends LinearOpMode {
  JoystickWrapper joystickWrapper;
  SwerveDrive swerveDrive;
  IMUWrapper imu;


  double speed;
  double rotSpeed;
  @Override
  public void runOpMode() {
    imu = new IMUWrapper(hardwareMap);
    imu.resetYaw();

    swerveDrive = new SwerveDrive(hardwareMap, imu, telemetry);

    joystickWrapper = new JoystickWrapper(gamepad1, gamepad2);

    waitForStart();

    while (opModeIsActive()) {
      // swerveDrive.updateRaw(telemetry, false, 0,0, -0.5, 0, 1.0, 1.0);

      if (joystickWrapper.gamepad1GetLeftBumperRaw()) {
        speed = 0.5;
        rotSpeed = 0.5;
      } else {
        speed = 1;
        rotSpeed = 1;
      }

      swerveDrive.update(telemetry, joystickWrapper, speed, rotSpeed);
      telemetry.update();
    }
  }
}
