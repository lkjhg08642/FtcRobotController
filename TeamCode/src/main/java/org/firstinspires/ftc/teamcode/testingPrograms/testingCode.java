package org.firstinspires.ftc.teamcode.testingPrograms;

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
    Servo intakeControl;
    Servo launcher;
    Servo arm;

    CRServo leftBelt;
    CRServo rightBelt;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;


    @Override
    public void runOpMode() throws InterruptedException {
        arm = hardwareMap.servo.get("arm");
        leftBelt = hardwareMap.crservo.get("leftBelt");
        rightBelt = hardwareMap.crservo.get("rightBelt");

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

        intakeControl = hardwareMap.servo.get("intakeControl");


        intakeControl.setDirection(Servo.Direction.REVERSE);
        intakeControl.setPosition(0);
        //launcher.setPosition(0.05);
        arm.setPosition(0);



        // test code


        waitForStart();

        while (opModeIsActive()) {
            //telemetry.addData("magnetPos", magnetLifter.getPosition());
            telemetry.addData("armPos", arm.getPosition());
            telemetry.addData("intakeControlPos", intakeControl.getPosition());
            telemetry.addData("upperSlide", upperSlide.getCurrentPosition());

//            if (gamepad2.x)
//                testServo1.setPosition(testServo1.getPosition()+0.1);
//            else if (gamepad2.y)
//                testServo1.setPosition(testServo1.getPosition()-0.1);
//            else
//                testServo1.setPosition(0);

//            if (gamepad2.a)
//                intakeControl.setPosition(testServo2.getPosition() + 0.1);
//            else if (gamepad2.b)
//                intakeControl.setPosition(testServo2.getPosition() - 0.1);
//            else
//                testServo2.setPosition(0);


            if (gamepad1.a)
                intakeControl.setPosition(intakeControl.getPosition() - 0.001);
                //launcher.setPosition(launcher.getPosition() - 0.001);
            else if (gamepad1.b)
                intakeControl.setPosition(intakeControl.getPosition() + 0.001);
                //launcher.setPosition(launcher.getPosition() + 0.001);

            if (gamepad1.dpad_left)
                arm.setPosition(arm.getPosition() - 0.001);
            else if (gamepad1.dpad_right)
                arm.setPosition(arm.getPosition() + 0.001);

            leftBelt.setPower(gamepad1.right_stick_y);
            rightBelt.setPower(-gamepad1.right_stick_y);
//            if (winch.getCurrentPosition() >= -10 && winch.getCurrentPosition() <= 1000) {
//                winch.setPower(-gamepad1.left_stick_y);
//            }
//            winch.setPower(-gamepad1.left_stick_y);

            if (upperSlide.getCurrentPosition() >= 0 && upperSlide.getCurrentPosition() <= 3000) {
                upperSlide.setPower(-gamepad1.left_stick_y * 0.75);
                lowerSlide.setPower(-gamepad1.left_stick_y * 0.75);
            }
            else {
                upperSlide.setPower(0);
                lowerSlide.setPower(0);
            }

            telemetry.update();
        }
    }
}
