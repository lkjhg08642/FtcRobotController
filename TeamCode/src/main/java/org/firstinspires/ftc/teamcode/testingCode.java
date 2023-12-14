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
        flapper = hardwareMap.servo.get("flapper");

        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        leftSlide.setDirection(DcMotor.Direction.REVERSE);

        ramp = hardwareMap.servo.get("ramp");
//        leftArm = hardwareMap.servo.get("leftArm");
        rightArm = hardwareMap.servo.get("rightArm");
        iio = hardwareMap.servo.get("iio");

        iio.setDirection(Servo.Direction.REVERSE);

        ramp.setPosition(0.02);
        rightArm.setPosition(0);
        ramp.setDirection(Servo.Direction.FORWARD);
        rightArm.setDirection(Servo.Direction.REVERSE);
        iio.setPosition(0);
        flapper.setPosition(0);
//        rightArm.setPosition(0);

        waitForStart();
        while (opModeIsActive()) {
            //if (leftSlide.getCurrentPosition() < 1000 && leftSlide.getCurrentPosition() >= 0) {
                leftSlide.setPower(-gamepad1.left_stick_y);
                rightSlide.setPower(-gamepad1.left_stick_y);
            //}
            if (gamepad1.dpad_up) {
            //    ramp.setPosition(ramp.getPosition() + 0.001);
//                leftArm.setPosition(leftArm.getPosition() + 0.01);
//                rightArm.setPosition(rightArm.getPosition() + 0.01);
            }
            else if (gamepad1.dpad_down) {
            //    ramp.setPosition(ramp.getPosition() - 0.001);
//                leftArm.setPosition(leftArm.getPosition() - 0.01);
//                rightArm.setPosition(rightArm.getPosition() - 0.01);
            }

            if(gamepad1.y){
                rightArm.setPosition(rightArm.getPosition() + 0.0001);
            }else if (gamepad1.a) {
                rightArm.setPosition(rightArm.getPosition() - 0.0001);
//                leftArm.setPosition(leftArm.getPosition() - 0.01);
//                rightArm.setPosition(rightArm.getPosition() - 0.01);
            }

            if(gamepad1.left_bumper){
                iio.setPosition(iio.getPosition() + 0.01);
            }else if (gamepad1.right_bumper) {
                iio.setPosition(iio.getPosition() - 0.01);
            }

            if(gamepad1.dpad_right){
                flapper.setPosition(flapper.getPosition() + 0.001);
            }else if (gamepad1.dpad_right) {
                flapper.setPosition(flapper.getPosition() - 0.001);
            }
            intakeMotor.setPower(-gamepad1.right_stick_y * 0.6);

            telemetry.addData("ramp pos", ramp.getPosition());
            telemetry.addData("rightarm pos", rightArm.getPosition());
            telemetry.addData("left slide pos", leftSlide.getCurrentPosition());
            telemetry.addData("right slide pos", rightSlide.getCurrentPosition());
            telemetry.addData("iio angle", iio.getPosition());
            telemetry.update();
        }
    }
}
