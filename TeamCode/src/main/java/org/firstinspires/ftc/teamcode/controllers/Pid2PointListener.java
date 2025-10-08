package org.firstinspires.ftc.teamcode.controllers;

public abstract class Pid2PointListener implements IPid2PointListener {
    /**
     * @return the acceptable tolerance in INCHES to the target position
     */
    double getLateralTolerance() {
        return 0.5;
    }

    /**
     * @return the acceptable tolerance in degrees to the target heading
     */
    double getHeadingToleranceDegrees() {
        return 2;
    }
}

