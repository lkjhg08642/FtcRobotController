package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp (name = "EddieTeleop")
public class Eddie_Test_Teleop extends LinearOpMode {
    public void runOpMode() {

        //used to set all motors to run int he same direction
        DcMotor[] movementMotors = new DcMotor[4];

        DcMotor frontRight = hardwareMap.dcMotor.get("frontRight");
        DcMotor frontLeft = hardwareMap.dcMotor.get("frontLeft");
        DcMotor backRight = hardwareMap.dcMotor.get("bottomRight");
        DcMotor backLeft = hardwareMap.dcMotor.get("bottomLeft");
        DcMotor caroMotor = hardwareMap.dcMotor.get("CaroMotor");
        double slowModeSpeed = 0.55;

        movementMotors = new DcMotor[]{frontRight, frontLeft, backRight, backLeft};

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor motors : movementMotors){
            motors.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();
        while (opModeIsActive()) {
            //All Driving Stuff
            if(gamepad1.left_bumper) {
                //slowMode
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * slowModeSpeed);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * slowModeSpeed);
                backLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * slowModeSpeed);
                backRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * slowModeSpeed);
            }
            else{
                //fastMode
                frontRight.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x);
                frontLeft.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);
                backLeft.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);
                backRight.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x);
            }
//            frontRight.setPower(-gamepad1.right_stick_x * 1.75);
//            frontLeft.setPower(gamepad1.right_stick_x * 1.75);
//            backLeft.setPower(-gamepad1.right_stick_x * 1.75);
//            backRight.setPower(gamepad1.right_stick_x * 1.75);

//            frontRight.setPower(-gamepad1.left_stick_x);
//            frontLeft.setPower(gamepad1.left_stick_x);
//            backLeft.setPower(gamepad1.left_stick_x);
//            backRight.setPower(-gamepad1.left_stick_x);

            //carosuel stuff

            caroMotor.setPower((gamepad1.right_trigger - gamepad1.left_trigger) * 0.75);

//            if(gamepad1.dpad_left){
//                caroMotor.setPower(-0.75);
//            }
//            else if (gamepad1.dpad_right){
//                caroMotor.setPower(0.75);
//            }
//            else{
//                caroMotor.setPower(0);
//            }

        }
    }
}
