package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name = "calibration")
public class testingCode extends LinearOpMode {
    Servo ramp;
    Servo rightArm;
    Servo leftArm;
    Servo iio;
    Servo flapper;
    Servo magnetLifter;
    Servo launcher;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx leftSlide;
    DcMotorEx rightSlide;
    DcMotorEx intakeMotor;

    @Override
    public void runOpMode() throws InterruptedException {
        magnetLifter = hardwareMap.servo.get("magnetLifter");
        launcher = hardwareMap.servo.get("launcher");
        magnetLifter.setDirection(Servo.Direction.REVERSE);
        launcher.setDirection(Servo.Direction.REVERSE);
        magnetLifter.setPosition(0);
        launcher.setPosition(0.05);
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("magnetPos", magnetLifter.getPosition());
            telemetry.addData("launcherPos", launcher.getPosition());
            if (gamepad1.dpad_down)
                magnetLifter.setPosition(magnetLifter.getPosition() - 0.001);
            else if (gamepad1.dpad_up)
                magnetLifter.setPosition(magnetLifter.getPosition() + 0.001);

            if (gamepad1.x)
                magnetLifter.setPosition(0.17);
            else if (gamepad1.y)
                magnetLifter.setPosition(0);

            if (gamepad1.a)
                launcher.setPosition(launcher.getPosition() - 0.001);
            else if (gamepad1.b)
                launcher.setPosition(launcher.getPosition() + 0.001);

            if (gamepad1.dpad_left)
                launcher.setPosition(0);
            else if (gamepad1.dpad_right)
                launcher.setPosition(0.2);
            telemetry.update();
        }
    }
}
