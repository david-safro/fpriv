package org.firstinspires.ftc.teamcode.opmodes;

import com.ThermalEquilibrium.homeostasis.Controllers.Feedback.BasicPID;
import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficients;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.SwervePod;
@TeleOp
public class GetZeroValues extends LinearOpMode {
    SwervePod swervePod0;
    SwervePod swervePod1;
    SwervePod swervePod2;
    SwervePod swervePod3;

    PIDCoefficients zero = new PIDCoefficients(0,0,0);
    @Override
    public void runOpMode() throws InterruptedException {
        swervePod0 = new SwervePod("ss0", "se0", "sm0", hardwareMap, zero, false, 0, -174.5, 143.8745, telemetry);
        swervePod1 = new SwervePod("ss1", "se1", "sm1", hardwareMap, zero, false, 0, 174.5, 143.8745, telemetry);
        swervePod2 = new SwervePod("ss2", "se2", "sm2", hardwareMap, zero, false, 0, -174.5, -143.8745, telemetry);
        swervePod3 = new SwervePod("ss3", "se3", "sm3", hardwareMap, zero, false, 0, 174.5, -143.8745, telemetry);

        waitForStart();

        while (!isStopRequested()) {
            telemetry.addData("Pod 0 Offset (deg)", swervePod0.getOffsetAngleDeg());
            telemetry.addData("Pod 1 Offset (deg)", swervePod1.getOffsetAngleDeg());
            telemetry.addData("Pod 2 Offset (deg)", swervePod2.getOffsetAngleDeg());
            telemetry.addData("Pod 3 Offset (deg)", swervePod3.getOffsetAngleDeg());
            telemetry.update();
        }
    }
}