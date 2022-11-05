package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import java.security.KeyStore;

@TeleOp (name="wow teleop")
public class pp_teleop extends LinearOpMode {
    public void runOpMode(){
        DcMotor allMotors[] = new DcMotor[4];
        //Configuring Motors
        DcMotor topLeft = hardwareMap.dcMotor.get("topLeft");
        DcMotor bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        DcMotor topRight = hardwareMap.dcMotor.get("topRight");
        DcMotor bottomRight = hardwareMap.dcMotor.get("bottomRight");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
        Servo leftArm = hardwareMap.servo.get("leftOrm");
        Servo rightArm = hardwareMap.servo.get("rightOrm");
        Servo sliderLeft = hardwareMap.servo.get("sliderLeft");
        Servo sliderRight = hardwareMap.servo.get("sliderRight");


        rightArm.setDirection(Servo.Direction.REVERSE);

        sliderLeft.setPosition(1);
        sliderRight.setPosition(0);
        leftArm.setPosition(1);
        rightArm.setPosition(1);

        //Declaring Variables
        boolean linkageUp = false;
        boolean armUp = false;
        double sliderPos = 0.475;
        double armPos = 0.425;

        waitForStart();
        while(opModeIsActive()) {
            //Drivetrain Controlling
            if (gamepad1.right_bumper) {
                //fastMode
                topRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
                topLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
//                for (int i=0; i < 3; i++){
//                    allMotors[i].setPower(gamepad1.right_stick_y);
            } else if (gamepad1.left_bumper) {
                //Micro Controls
                topRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.075);
                topLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.075);
                bottomLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.075);
                bottomRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.075);
            } else {
                //Regular Speed
                topRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.4);
                topLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.4);
                bottomLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.4);
                bottomRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.4);
            }
            //Intake Controls
            leftIntake.setPower(gamepad2.right_stick_y);
            rightIntake.setPower(-gamepad2.right_stick_y);

            //Outtake Control

            //Linkage
            if (gamepad2.dpad_up) {
                sliderLeft.setPosition(1 - sliderPos);
                sliderRight.setPosition(sliderPos);
                linkageUp = true;
            } else if (gamepad2.dpad_down && armUp == false) {
                sliderLeft.setPosition(1);
                sliderRight.setPosition(0);
                linkageUp = false;
            }
            //Arm
            if (gamepad2.dpad_right && linkageUp == true) {
                leftArm.setPosition(armPos);
                rightArm.setPosition(armPos);
                armUp = true;
            }
            if (gamepad2.dpad_left) {
                leftArm.setPosition(1);
                rightArm.setPosition(1);
                armUp = false;
            }
        }
    }
}
