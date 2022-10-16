package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name="wow teleop")
public class pp_teleop extends LinearOpMode {
    public void runOpMode(){
        DcMotor allMotors[] = new DcMotor[4];
        //Configuring Motors
        DcMotor frontLeft = hardwareMap.dcMotor.get("frontLeft");
        DcMotor bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        DcMotor frontRight = hardwareMap.dcMotor.get("topRight");
        DcMotor bottomRight = hardwareMap.dcMotor.get("bottomRight");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        //Configuring Servos
        Servo leftIntake = hardwareMap.servo.get("leftIntake");
        Servo rightIntake = hardwareMap.servo.get("rightIntake");
        Servo leftArm = hardwareMap.servo.get("leftArm");
        Servo rightArm = hardwareMap.servo.get("rightArm");
        Servo gripper = hardwareMap.servo.get("gipper");
        Servo slider = hardwareMap.servo.get("slider");
        //Declaring Variables

        while(opModeIsActive()){
            //Drivetrain Controlling
            if (gamepad1.right_bumper){
                //fastMode
                frontRight.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x);
                frontLeft.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);
                bottomLeft.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);
                bottomRight.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x);
//                for (int i=0; i < 3; i++){
//                    allMotors[i].setPower(gamepad1.right_stick_y);
                }
            else {
                frontRight.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x * 0.75);
                frontLeft.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x * 0.75);
                bottomLeft.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x * 0.75);
                bottomRight.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x * 0.75);
            }
        }
    }
}
