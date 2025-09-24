package org.firstinspires.ftc.teamcode.opmodes;

import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficients;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.SwervePod;
@TeleOp
public class GetZeroValues extends LinearOpMode {

    public static double offset0 = 114.535 + 62.9 + 24.2 - 25.4;
    public static double offset1 = 87.49 ;
    public static double offset2 = 178 - 14.6;
    public static double offset3 = 164.4 - 53.8 + 31.1;

            SwervePod swervePod0;
    SwervePod swervePod1;
    SwervePod swervePod2;
    SwervePod swervePod3;

    PIDCoefficients zeroPid = new PIDCoefficients(0,0,0);
    @Override
    public void runOpMode() throws InterruptedException {
        swervePod2 = new SwervePod("ss2", "se2", "sm2", hardwareMap, zeroPid, false, true, offset2, -174.5, 143.8745, telemetry);
        swervePod1 = new SwervePod("ss1", "se1", "sm1", hardwareMap, zeroPid, false, false, offset1, 174.5, 143.8745, telemetry);
        swervePod3 = new SwervePod("ss3", "se3", "sm3", hardwareMap, zeroPid, false, false, offset3, -174.5, -143.8745, telemetry);
        swervePod0 = new SwervePod("ss0", "se0", "sm0", hardwareMap, zeroPid, false, true, offset0, 174.5, -143.8745, telemetry);

        swervePod0.setServoPower(0);
        swervePod1.setServoPower(0);
        swervePod2.setServoPower(0);
        swervePod3.setServoPower(0);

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