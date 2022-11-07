package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.text.Normalizer;

import fi.iki.elonen.NanoHTTPD;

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
        Servo gripper = hardwareMap.servo.get("gripper");
        rightArm.setDirection(Servo.Direction.REVERSE);

        //Declaring Variables
        boolean linkageUp = false;
        boolean armUp = false;
        boolean armAllDown = false;
        double sliderPosUp = 0.475;
        double sliderPosDn = 0.05;
        double armPosUp = 0.575;
        double armPosDn = 0.045;

        sliderLeft.setPosition(1 - sliderPosDn);
        sliderRight.setPosition(sliderPosDn);
        leftArm.setPosition(armPosDn);
        rightArm.setPosition(armPosDn);
        gripper.setPosition(0);

        waitForStart();
        while(opModeIsActive()) {
            //Drivetrain Controlling
            if (gamepad1.right_bumper) {
                //fastMode
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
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
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.4);
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.4);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.4);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.4);
            }
            //Intake Controls
//            leftIntake.setPower(gamepad2.right_stick_y);
//            rightIntake.setPower(-gamepad2.right_stick_y);
            if(gamepad2.cross){
                leftIntake.setPower(-1);
                rightIntake.setPower(1);
            }

            //Outtake Controls
            if (gamepad2.dpad_up){
                gripper.setPosition(0.3);
                timer(0.1);
                sliderLeft.setPosition(1 - sliderPosUp);
                sliderRight.setPosition(sliderPosUp);
                timer(0.5);
                leftArm.setPosition(armPosUp);
                rightArm.setPosition(armPosUp);
            }

            if (gamepad2.dpad_right){
                gripper.setPosition(0);
                timer(0.2);
                leftArm.setPosition(armPosDn);
                rightArm.setPosition(armPosDn);
                timer(0.5);
                sliderLeft.setPosition(1 - sliderPosDn);
                sliderRight.setPosition(sliderPosDn);
            }

            //Linkage
/*
            if (gamepad2.dpad_up) {
                sliderLeft.setPosition(1 - sliderPosUp);
                sliderRight.setPosition(sliderPosUp);
                linkageUp = true;
            } else if (gamepad2.dpad_down && armUp == false) {
                sliderLeft.setPosition(1 - sliderPosDn);
                sliderRight.setPosition(sliderPosDn);

                linkageUp = false;
            }

            //Arm
            if (gamepad2.dpad_right && linkageUp == true) {
                leftArm.setPosition(armPosUp);
                rightArm.setPosition(armPosUp);
                armUp = true;
            }
            if (gamepad2.dpad_left){
                leftArm.setPosition(armPosDn);
                rightArm.setPosition(armPosDn);
                armUp = false;
            }
            //gripper
            if(gamepad2.square){
                gripper.setPosition(0.3);
            }
            if(gamepad2.circle){
                gripper.setPosition(0);
            }
 */
        }

    }
    ElapsedTime tim = new ElapsedTime();
    boolean weDoneYet = false;
    public void timer(double time){
        while (!weDoneYet && opModeIsActive()){
            tim.reset();
            while(opModeIsActive() && tim.milliseconds() < time*1000){}
            weDoneYet = true;
        }
    }
}
