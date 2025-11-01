package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.opmodes.Pid2PointTestDirect.headingKD;
import static org.firstinspires.ftc.teamcode.opmodes.Pid2PointTestDirect.headingKP;

import com.ThermalEquilibrium.homeostasis.Controllers.Feedback.BasicPID;
import com.ThermalEquilibrium.homeostasis.Parameters.PIDCoefficients;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.wrappers.BaseIMU;
import org.firstinspires.ftc.teamcode.wrappers.JoystickWrapper;

public class AngleSwerveDrive extends SwerveDrive{
    BasicPID headingPid = new BasicPID(new PIDCoefficients(headingKP, 0, headingKD));
    double targetHeadingDegrees = 0;

    public AngleSwerveDrive(HardwareMap hardwareMap, BaseIMU localizer, double[] pod0Offsets, double[] pod1Offsets, double[] pod2Offsets, double[] pod3Offsets, Telemetry telemetry) {
        super(hardwareMap, localizer, pod0Offsets, pod1Offsets, pod2Offsets, pod3Offsets, telemetry);
    }

    public AngleSwerveDrive(HardwareMap hardwareMap, BaseIMU localizer, Telemetry telemetry) {
       super(hardwareMap, localizer, telemetry);
    }


    @Override
    public void update(Telemetry telemetry, JoystickWrapper joystickWrapper, double speed,
                       double rotSpeed) {
        if (Math.hypot(joystickWrapper.gamepad1GetRightStickX(), joystickWrapper.gamepad1GetRightStickY()) > 0.05) {
            targetHeadingDegrees = Math.atan2(-joystickWrapper.gamepad1GetRightStickY(),
                    joystickWrapper.gamepad1GetRightStickX()) * 180 / Math.PI;
            targetHeadingDegrees -= 90; //we want 0 degrees to be facing up, not right
            targetHeadingDegrees = normalizeAngle(targetHeadingDegrees);
        }

        double headingPower = -headingPid.calculate(targetHeadingDegrees, super.localizer.getHeadingDegrees());//negative bc counterclockwise is positive

        super.updateRaw(telemetry, joystickWrapper.gamepad1GetLeftStickDown(),
                joystickWrapper.gamepad1GetLeftStickX(), joystickWrapper.gamepad1GetLeftStickY(),
                headingPower, 0, speed,
                rotSpeed);
    }

    public double normalizeAngle(double angle) {
        while (angle > 180) {
            angle -= 360;
        }
        while (angle < -180) {
            angle += 360;
        }
        return angle;
    }
}
