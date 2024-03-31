package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name = "calibration")

public class testingCode extends LinearOpMode {
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;
    Servo launcher;
    Servo arm;

    Servo testServo1;
    Servo testServo2;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;
    DcMotorEx winch;

    @Override
    public void runOpMode() throws InterruptedException {
        winch = hardwareMap.get(DcMotorEx.class, "winch");
        winch.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        winch.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        magnetLifter = hardwareMap.servo.get("magnetLifter");
        arm = hardwareMap.servo.get("arm");

        //launcher = hardwareMap.servo.get("launcher");
        //launcher.setDirection(Servo.Direction.REVERSE);

        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");
        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");

        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        lowerSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lowerSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        upperSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");

        intakeControl.setPosition(0);

        magnetLifter.setPosition(0);
        //launcher.setPosition(0.05);
        //arm.setDirection(Servo.Direction.REVERSE);
        arm.setPosition(0.1);

        winch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // test code
        testServo1 = hardwareMap.servo.get("testServo1");
        testServo2 = hardwareMap.servo.get("testServo2");


        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("magnetPos", magnetLifter.getPosition());
            telemetry.addData("armPos", arm.getPosition());
            telemetry.addData("intakeControlPos", intakeControl.getPosition());
            telemetry.addData("upperSlide", upperSlide.getCurrentPosition());
            if (gamepad1.dpad_down)
                magnetLifter.setPosition(magnetLifter.getPosition() - 0.001);
            else if (gamepad1.dpad_up)
                magnetLifter.setPosition(magnetLifter.getPosition() + 0.001);

            if (gamepad1.x)
                magnetLifter.setPosition(0.17);
            else if (gamepad1.y)
                magnetLifter.setPosition(0);

            if (gamepad2.x)
                testServo1.setPosition(testServo1.getPosition()+0.1);
            else if (gamepad2.y)
                testServo1.setPosition(testServo1.getPosition()-0.1);
            else
                testServo1.setPosition(0);

            if (gamepad2.a)
                testServo2.setPosition(testServo2.getPosition() + 0.1);
            else if (gamepad2.b)
                testServo2.setPosition(testServo2.getPosition() - 0.1);
            else
                testServo2.setPosition(0);


            if (gamepad1.a)
                intakeControl.setPosition(intakeControl.getPosition() - 0.001);
                //launcher.setPosition(launcher.getPosition() - 0.001);
            else if (gamepad1.b)
                intakeControl.setPosition(intakeControl.getPosition() + 0.001);
                //launcher.setPosition(launcher.getPosition() + 0.001);

            if (gamepad1.dpad_left)
                arm.setPosition(arm.getPosition() - 0.01);
            else if (gamepad1.dpad_right)
                arm.setPosition(arm.getPosition() + 0.01);

            intaker.setPower(gamepad1.right_stick_y);
//            if (winch.getCurrentPosition() >= -10 && winch.getCurrentPosition() <= 1000) {
//                winch.setPower(-gamepad1.left_stick_y);
//            }
//            winch.setPower(-gamepad1.left_stick_y);

            if (upperSlide.getCurrentPosition() >= 0 && upperSlide.getCurrentPosition() <= 1000) {
                upperSlide.setPower(-gamepad1.left_stick_y * 0.75);
                lowerSlide.setPower(-gamepad1.left_stick_y * 0.75);
            }

            telemetry.update();
        }
    }
}
