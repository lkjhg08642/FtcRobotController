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

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx leftSlide;
    DcMotorEx rightSlide;
    DcMotorEx intakeMotor;

    @Override
    public void runOpMode() throws InterruptedException {
        leftSlide = hardwareMap.get(DcMotorEx .class,"leftSlide");
        rightSlide = hardwareMap.get(DcMotorEx.class,"rightSlide");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        leftSlide.setDirection(DcMotor.Direction.REVERSE);

        ramp = hardwareMap.servo.get("ramp");
        leftArm = hardwareMap.servo.get("leftArm");
        rightArm = hardwareMap.servo.get("rightArm");
//        iio = hardwareMap.servo.get("iio");
        leftArm.setDirection(Servo.Direction.REVERSE);

        leftArm.setPosition(0);
        rightArm.setPosition(0);
        telemetry.addData("slideLength", leftSlide.getCurrentPosition());
        waitForStart();
        while (opModeIsActive()) {
            if (leftSlide.getCurrentPosition() < 1000 && leftSlide.getCurrentPosition() >= 0) {
                leftSlide.setPower(-gamepad1.right_stick_y);
                rightSlide.setPower(-gamepad1.right_stick_y);
            }
            if (gamepad1.dpad_up) {
                leftArm.setPosition(leftArm.getPosition() + 0.01);
                rightArm.setPosition(rightArm.getPosition() + 0.01);
            }
            else if (gamepad1.dpad_down) {
                leftArm.setPosition(leftArm.getPosition() - 0.01);
                rightArm.setPosition(rightArm.getPosition() - 0.01);
            }


        }
    }
}
