package org.firstinspires.ftc.teamcode.opmodes;

import com.ThermalEquilibrium.homeostasis.Controllers.Feedback.AngleController;
import com.ThermalEquilibrium.homeostasis.Controllers.Feedback.BasicPID;
import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficients;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.controllers.Pid2PointListener;
import org.firstinspires.ftc.teamcode.controllers.Pid2PointTask;
import org.firstinspires.ftc.teamcode.controllers.SequentialTask;
import org.firstinspires.ftc.teamcode.robot.SwerveDrive;
import org.firstinspires.ftc.teamcode.wrappers.IMUWrapper;
import org.firstinspires.ftc.teamcode.wrappers.JoystickWrapper;
import org.firstinspires.ftc.teamcode.wrappers.PinpointLocalizer;

@Config
@TeleOp
public class Pid2PointTestDirect extends LinearOpMode {

    public static double xyKP = 0.18;
    public static double xyKD = 1.0;

    public static double headingKP = 0.0515;
    public static double headingKD = 0.25;

    JoystickWrapper joystickWrapper;
    SwerveDrive swerveDrive;
    PinpointLocalizer localizer;
    IMUWrapper imuLocalizer;

    SequentialTask taskList = new SequentialTask();

    public double lastTargetX, lastTargetY, lastTargetHeading;
    public static double targetX = 0;
    public static double targetY = 0;
    public static double targetHeading = 0;
    Pose2D targetPose = new Pose2D(DistanceUnit.INCH,targetX, targetY, AngleUnit.DEGREES, targetHeading);

    BasicPID xyPid;
    BasicPID headingPidInner;

    TelemetryPacket packet = new TelemetryPacket();
    FtcDashboard dashboard = FtcDashboard.getInstance();
    @Override
    public void runOpMode() throws InterruptedException {

        lastTargetX = 0;
        lastTargetY = 0;
        lastTargetHeading = 0;

        localizer = new PinpointLocalizer(hardwareMap);
//        imuLocalizer = new IMUWrapper(hardwareMap);
//        imuLocalizer.resetYaw();

        swerveDrive = new SwerveDrive(hardwareMap, localizer, telemetry);
//        swerveDrive = new SwerveDrive(hardwareMap, imuLocalizer, telemetry);
        joystickWrapper = new JoystickWrapper(gamepad1, gamepad2);


        xyPid = new BasicPID(new PIDCoefficients(xyKP, 0, xyKD));
        headingPidInner = new BasicPID(new PIDCoefficients(headingKP, 0, headingKD));

        waitForStart();

        while (opModeIsActive()) {

            if (targetX != lastTargetX || targetY != lastTargetY || targetHeading != lastTargetHeading) {
                lastTargetX = targetX;
                lastTargetY = targetY;
                lastTargetHeading = targetHeading;
                targetPose = new Pose2D(DistanceUnit.INCH, targetX, targetY, AngleUnit.DEGREES, targetHeading);
            }

            double xError = targetPose.getX(DistanceUnit.INCH)
                    - localizer.getPose().getX(DistanceUnit.INCH);
            double yError = targetPose.getY(DistanceUnit.INCH)
                    - localizer.getPose().getY(DistanceUnit.INCH);

            double translationAngle = Math.atan2(xError, -yError);
            double xyError = Math.sqrt(xError * xError + yError * yError);

            double xyPower = xyPid.calculate(0, -xyError);


//            telemetry.addData("Target Heading inside execute loop", targetPose.getHeading(AngleUnit.DEGREES));
////            telemetry.addData("Current Heading inside execute loop", imuLocalizer.getHeadingDegrees());
//            telemetry.addData("Current Heading inside execute loop", imuLocalizer.getHeadingRadians());
            double headingPower = - headingPidInner.calculate(targetPose.getHeading(AngleUnit.DEGREES),
                    localizer.getPose().getHeading(AngleUnit.DEGREES));//negative bc counterclockwise is positive
//            double headingPower = -(headingPidInner.calculate(targetPose.getHeading(AngleUnit.DEGREES),
//                    imuLocalizer.getHeadingDegrees()));//negative bc counterclockwise is positive

//            telemetry.addData("Heading Error: ", targetPose.getHeading(AngleUnit.DEGREES) - imuLocalizer.getHeadingDegrees());

            // Clamp outputs to [-1, 1]

            xyPower = Range.clip(xyPower, 0, 1);
            headingPower = Range.clip(headingPower, -1, 1);

            double xPower = xyPower * Math.cos(translationAngle);
            double yPower = xyPower * Math.sin(translationAngle);
            yPower *= -1; //FLIP BECAUSE JOYSTICK Y IS FLIPPED

            telemetry.addData("Current X", localizer.getPose().getX(DistanceUnit.INCH));
            telemetry.addData("Current Y", localizer.getPose().getY(DistanceUnit.INCH));
            telemetry.addData("Current Heading", localizer.getPose().getHeading(AngleUnit.DEGREES));
            telemetry.addData("Target X", targetX);
            telemetry.addData("Target Y", targetY);
            telemetry.addData("Target Heading", targetHeading);
            telemetry.addData("xPower", xPower);
            telemetry.addData("yPower", yPower);
            telemetry.addData("headingPower", headingPower);

            //equivalent of telemetry for FTC dash
            packet.put("Current X", localizer.getPose().getX(DistanceUnit.INCH));
            packet.put("Current Y", localizer.getPose().getY(DistanceUnit.INCH));
            packet.put("Current Heading", localizer.getPose().getHeading(AngleUnit.DEGREES));
            packet.put("Target X", targetX);
            packet.put("Target Y", targetY);
            packet.put("Target Heading", targetHeading);
            packet.put("xPower", xPower);
            packet.put("yPower", yPower);
            packet.put("headingPower", headingPower);


            swerveDrive.updateRaw(telemetry, false, xPower, yPower,
                    headingPower, 0, 0.5, 0.5);

            localizer.update();
            telemetry.update();
            dashboard.sendTelemetryPacket(packet); //equivalent of telemetry.update() for ftc dash
        }
    }
}
