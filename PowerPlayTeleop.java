package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name="wow teleop")
public class pp_teleop extends LinearOpMode {
    public void runOpMode(){
        DcMotor allMotors[] = new DcMotor[4];
        //Configuring Motors
        DcMotor frontLeft = hardwareMap.dcMotor.get("topLeft");
        DcMotor bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        DcMotor frontRight = hardwareMap.dcMotor.get("topRight");
        DcMotor bottomRight = hardwareMap.dcMotor.get("bottomRight");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
//        Servo leftArm = hardwareMap.servo.get("leftArm");
//        Servo rightArm = hardwareMap.servo.get("rightArm");
//        Servo gripper = hardwareMap.servo.get("gipper");
//        Servo leftSlider = hardwareMap.servo.get("rightSlider");
//        Servo rightSlider = hardwareMap.servo.get("rightSlider");
        //Remember to change the config names
        //Declaring Variables

        waitForStart();
        while(opModeIsActive()){
            //Drivetrain Controlling
            if (gamepad1.right_bumper){
                //fastMode
                frontRight.setPower(gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x);
                frontLeft.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);
                bottomLeft.setPower(gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);
                bottomRight.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x);
//                for (int i=0; i < 3; i++){
//                    allMotors[i].setPower(gamepad1.right_stick_y);
                }
            else if (gamepad1.left_bumper){
                //Micro Controls
                frontRight.setPower((gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.075);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.075);
                bottomLeft.setPower((gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.075);
                bottomRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.075);
            }
            else {
                //Regular Speed
                frontRight.setPower((gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.4);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.4);
                bottomLeft.setPower((gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.4);
                bottomRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.4);
            }
            //Intake Controls
            leftIntake.setPower(gamepad2.right_stick_y);
            rightIntake.setPower(-gamepad2.right_stick_y);
        }
    }
}
