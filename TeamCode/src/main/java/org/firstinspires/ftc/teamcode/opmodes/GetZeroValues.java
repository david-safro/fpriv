package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.robot.SwervePod;

public class GetZeroValues extends LinearOpMode {
    SwervePod swervePod1;
    SwervePod swervePod2;
    SwervePod swervePod3;
    SwervePod swervePod4;
    @Override
    public void runOpMode() throws InterruptedException {
        swervePod1 = new SwervePod("servo1", "encoder1", "motor1", hardwareMap, null, false, 0, 0, 0, telemetry);
        swervePod2 = new SwervePod("servo2", "encoder2", "motor2", hardwareMap, null, false, 0, 0, 0, telemetry);
        swervePod3 = new SwervePod("servo3", "encoder3", "motor3", hardwareMap, null, false, 0, 0, 0, telemetry);
        swervePod4 = new SwervePod("servo4", "encoder4", "motor4", hardwareMap, null, false, 0, 0, 0, telemetry);

        waitForStart();

        while (!isStopRequested()) {
            telemetry.addData("Pod 1 Offset (deg)", swervePod1.getOffsetAngleDeg());
            telemetry.addData("Pod 2 Offset (deg)", swervePod2.getOffsetAngleDeg());
            telemetry.addData("Pod 3 Offset (deg)", swervePod3.getOffsetAngleDeg());
            telemetry.addData("Pod 4 Offset (deg)", swervePod4.getOffsetAngleDeg());
            telemetry.update();
        }
    }
}