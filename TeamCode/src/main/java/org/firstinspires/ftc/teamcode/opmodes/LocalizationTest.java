package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.SwerveDrive;
import org.firstinspires.ftc.teamcode.wrappers.JoystickWrapper;
import org.firstinspires.ftc.teamcode.wrappers.PinpointLocalizer;

@TeleOp
public class LocalizationTest extends LinearOpMode {
  JoystickWrapper joystickWrapper;
  SwerveDrive swerveDrive;
  PinpointLocalizer localizer;
  double speed, rotSpeed;
  @Override
  public void runOpMode() throws InterruptedException {
    waitForStart();

    localizer = new PinpointLocalizer(hardwareMap);
    swerveDrive = new SwerveDrive(hardwareMap, localizer, telemetry);
    joystickWrapper = new JoystickWrapper(gamepad1, gamepad2);

    while (opModeIsActive()) {
      localizer.update();
      telemetry.addData("X (in)", localizer.getX());
      telemetry.addData("Y (in)", localizer.getY());
      telemetry.addData("Heading (deg)", localizer.getHeadingDegrees());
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
