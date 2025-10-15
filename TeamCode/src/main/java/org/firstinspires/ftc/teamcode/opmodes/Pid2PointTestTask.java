package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.controllers.Pid2PointListener;
import org.firstinspires.ftc.teamcode.controllers.Pid2PointTask;
import org.firstinspires.ftc.teamcode.controllers.SequentialTask;
import org.firstinspires.ftc.teamcode.robot.SwerveDrive;
import org.firstinspires.ftc.teamcode.wrappers.JoystickWrapper;
import org.firstinspires.ftc.teamcode.wrappers.PinpointLocalizer;

@Config
@TeleOp
public class Pid2PointTestTask extends LinearOpMode {
    JoystickWrapper joystickWrapper;
    SwerveDrive swerveDrive;
    PinpointLocalizer localizer;

    SequentialTask taskList = new SequentialTask();

    public double lastTargetX, lastTargetY, lastTargetHeading;
    public static double targetX = 0;
    public static double targetY = 0;
    public static double targetHeading = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();

        lastTargetX = 0;
        lastTargetY = 0;
        lastTargetHeading = 0;

        localizer = new PinpointLocalizer(hardwareMap);
        swerveDrive = new SwerveDrive(hardwareMap, localizer, telemetry);
        joystickWrapper = new JoystickWrapper(gamepad1, gamepad2);


        while (opModeIsActive()) {
            if (targetX != lastTargetX || targetY != lastTargetY || targetHeading != lastTargetHeading) {
                taskList.clear();

                taskList.add(createP2PTask(targetX, targetY, targetHeading));

                lastTargetX = targetX;
                lastTargetY = targetY;
                lastTargetHeading = targetHeading;
            }


            localizer.update();

            telemetry.addData("targetX (in)", targetX);
            telemetry.addData("targetY (in)", targetY);
            telemetry.addData("targetHeading (deg)", targetHeading);

            telemetry.addData("X (in)", localizer.getX());
            telemetry.addData("Y (in)", localizer.getY());
            telemetry.addData("Heading (deg)", localizer.getHeadingDegrees());



            taskList.execute(telemetry);


            telemetry.update();
        }
    }


    public Pid2PointTask createP2PTask(double targetX, double targetY, double targetHeading) {
        return new Pid2PointTask(new Pid2PointListener() {
            @Override
            public void execute(double leftJoystickX, double leftJoystickY, double rightJoystickX) {
                swerveDrive.updateRaw(telemetry, false, leftJoystickX, leftJoystickY,
                        rightJoystickX, 0, 0.5, 0.5);
            }

            @Override
            public Pose2D getCurrentPose() {
                return localizer.getPose();
            }

            @Override
            public Pose2D getTargetPose() {
                return new Pose2D(DistanceUnit.INCH, targetX, targetY, AngleUnit.DEGREES, targetHeading);
            }

            public double getLateralTolerance() {
                return -1;
            }

            public double getHeadingToleranceDegrees() {
                return -1;
            }
        });
    }
}
