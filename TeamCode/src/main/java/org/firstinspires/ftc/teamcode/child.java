package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.openftc.easyopencv.OpenCvWebcam;

@TeleOp
public class child extends LinearOpMode {

    private DcMotorEx topLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx topRight;
    private DcMotorEx lowerArm;
    private DcMotorEx upperArm;

    public void runOpMode() {
        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class, "topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        lowerArm = hardwareMap.get(DcMotorEx.class, "lowerArm");
        upperArm = hardwareMap.get(DcMotorEx.class, "upperArm");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        lowerArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        upperArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        upperArm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerArm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        //Configuring Servos
        //Servo sliderRight = hardwareMap.servo.get("sliderRight");

        //Declaring Variables
        double sliderPosUp = 0.475;
        double sliderPosDn = 0.05;

        double armPosUp = 0.475;
        double armPosDn = 0.012;

        int upUpper = -78;
        int upLower = 574;

        int dnUpper = -40;
        int dnLower = -10;

        double powerLower;
        double powerUpper;

//        upperArm.setTargetPosition(dnUpper);
//        lowerArm.setTargetPosition(dnLower);
//        upperArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        lowerArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        upperArm.setPower(0.75);
//        lowerArm.setPower(0.75);

        //Init Servo Positions
        //sliderRight.setPosition(0);
        boolean override = false;

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.right_bumper && override == false) {
                //Fast Mode
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
            } else if (gamepad1.left_bumper && override == false) {
                //Micro Controls
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            } else if (override == false){
                //Regular Speed
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.3);
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.3);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.3);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.3);
            }

            if (gamepad2.left_bumper){
                override = true;
                topRight.setPower((-gamepad2.right_stick_y - gamepad2.right_stick_x - gamepad2.left_stick_x) * 0.6);
                topLeft.setPower((-gamepad2.right_stick_y + gamepad2.right_stick_x + gamepad2.left_stick_x) * 0.6);
                bottomLeft.setPower((-gamepad2.right_stick_y - gamepad2.right_stick_x + gamepad2.left_stick_x) * 0.6);
                bottomRight.setPower((-gamepad2.right_stick_y + gamepad2.right_stick_x - gamepad2.left_stick_x) * 0.6);
            }else {
                override = false;
            }
        }
    }
}
