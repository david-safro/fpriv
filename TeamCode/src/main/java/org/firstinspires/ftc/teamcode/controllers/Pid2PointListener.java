package org.firstinspires.ftc.teamcode.controllers;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public interface Pid2PointListener {
        void execute(double leftJoystickX, double leftJoystickY, double rightJoystickX);

        Pose2D getCurrentPose();

        Pose2D getTargetPose();
        double getLateralTolerance();

        double getHeadingToleranceDegrees();
}


