package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.wrappers.PinpointLocalizer;

@TeleOp
public class LocalizationTest extends LinearOpMode {
  PinpointLocalizer localizer;

  @Override
  public void runOpMode() throws InterruptedException {
    waitForStart();

    localizer = new PinpointLocalizer(hardwareMap);

    while (opModeIsActive()) {
      localizer.update();
      telemetry.addData("X (in)", localizer.getX());
      telemetry.addData("Y (in)", localizer.getY());
      telemetry.addData("Heading (deg)", localizer.getHeadingDegrees());
      telemetry.update();
    }
  }
}
