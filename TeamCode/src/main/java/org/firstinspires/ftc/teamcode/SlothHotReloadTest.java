package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Sloth Hot Reload Test", group = "Test")
public class SlothHotReloadTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("Waiting for start...");
        telemetry.addLine("Hot reload should work automatically!");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("Sloth Hot Reload Active!");
            telemetry.addLine("Try ss this message and use deploySloth task!");
            telemetry.update();

            sleep(100);
        }
    }
}