package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.openftc.easyopencv.OpenCvWebcam;

@TeleOp
public class tempArmTeleOp extends LinearOpMode {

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
        upperArm.setDirection(DcMotorSimple.Direction.REVERSE);

        lowerArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        upperArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        upperArm.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        lowerArm.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        upperArm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerArm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        //Configuring Servos
        //Servo sliderRight = hardwareMap.servo.get("sliderRight");

        //Declaring Variables
        double sliderPosUp = 0.475;
        double sliderPosDn = 0.05;

        double armPosUp = 0.475;
        double armPosDn = 0.012;

        int upUpper = -700;
        int upLower = 561;

        int dnUpper = 0;
        int dnLower = -10;

        double powerLower;
        double powerUpper;

        telemetry.addData("upperArm pos", upperArm.getCurrentPosition());
        telemetry.addData("lowerArm pos", lowerArm.getCurrentPosition());
        telemetry.update();

//        upperArm.setTargetPosition(-1);
//        lowerArm.setTargetPosition(dnLower);
//        lowerArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        upperArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        lowerArm.setPower(0.75);
//        sleep(2000);
        upperArm.setPower(5);
        telemetry.update();


        //Init Servo Positions
        //sliderRight.setPosition(0);

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.right_bumper) {
                //Fast Mode
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
            } else if (gamepad1.left_bumper) {
                //Micro Controls
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
            } else {
                //Regular Speed
                topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
                topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
            }

            if (gamepad2.right_bumper) {
                //Fast Mode
                upperArm.setPower(-gamepad2.right_stick_y);
                lowerArm.setPower(-gamepad2.left_stick_y);
            }else {
                upperArm.setPower(-gamepad2.right_stick_y * 0.5);
                lowerArm.setPower(-gamepad2.left_stick_y * 0.5);
            }

//            if (gamepad2.dpad_up){
//                upperArm.setTargetPosition(upUpper);
//                lowerArm.setTargetPosition(upLower);
//                upperArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                lowerArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                upperArm.setPower(0.3);
//                lowerArm.setPower(0.5);
////                while(opModeIsActive() && (upperArm.getCurrentPosition() != upperArm.getTargetPosition() & lowerArm.getCurrentPosition() != lowerArm.getTargetPosition())){
////                    powerUpper = 1-((upperArm.getCurrentPosition()/upperArm.getTargetPosition()));
////                    powerLower = 1-((lowerArm.getCurrentPosition()/lowerArm.getTargetPosition()));
////                    upperArm.setPower(powerUpper);
////                    lowerArm.setPower(powerLower);
////                    telemetry.addData("upperArm pos", upperArm.getCurrentPosition());
////                    telemetry.addData("lowerArm pos", lowerArm.getCurrentPosition());
////                    telemetry.update();
////                }
//            }
//
//            if (gamepad2.dpad_down){
//                upperArm.setTargetPosition(dnUpper);
//                lowerArm.setTargetPosition(dnLower);
//                upperArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                lowerArm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                upperArm.setPower(0.3);
//                lowerArm.setPower(0.5);
////                while(opModeIsActive() && (upperArm.getCurrentPosition() != upperArm.getTargetPosition() & lowerArm.getCurrentPosition() != lowerArm.getTargetPosition())){
////                    powerUpper = 1-((upperArm.getTargetPosition()/upperArm.getCurrentPosition()));
////                    powerLower = 1-((lowerArm.getTargetPosition()/lowerArm.getCurrentPosition()));
////                    upperArm.setPower(powerUpper);
////                    lowerArm.setPower(powerLower);
////                    telemetry.addData("upperArm pos", upperArm.getCurrentPosition());
////                    telemetry.addData("lowerArm pos", lowerArm.getCurrentPosition());
////                    telemetry.update();
////                }
//            }

            telemetry.addData("upperArm pos", upperArm.getCurrentPosition());
            telemetry.addData("lowerArm pos", lowerArm.getCurrentPosition());
            telemetry.update();
        }
    }
}
