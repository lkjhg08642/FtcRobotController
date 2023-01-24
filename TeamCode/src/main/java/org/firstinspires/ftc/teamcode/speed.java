package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "servoTesting")
public class speed extends LinearOpMode {
    Servo sliderRight;
    Servo sliderLeft;

    @Override
    public void runOpMode() {
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
        Servo leftArm = hardwareMap.servo.get("leftOrm");
        Servo rightArm = hardwareMap.servo.get("rightOrm");
        sliderLeft = hardwareMap.servo.get("sliderLeft");
        sliderRight = hardwareMap.servo.get("sliderRight");
        Servo gripper = hardwareMap.servo.get("gripper");
        Servo resetZero = hardwareMap.servo.get("sad");
        rightArm.setDirection(Servo.Direction.REVERSE);

        //Variables
        double sliderPosUp = 0.475;
        double sliderMedPosUp = 0.3;
        double sliderPosDn = 0.05;

        double armPosUp = 0.475;
        double armPosMedUp = 0.615;
        double armLowPosUp = 0.7275;
        double armPosDn = 0.012;
        double armCyclePosUp = 0.77;
        double armCyclePosDn = 0.8;

        //Init Servo Position
//        sliderLeft.setPosition(1 - sliderPosDn);
//        sliderRight.setPosition(sliderPosDn);
//        leftArm.setPosition(armPosDn);
//        rightArm.setPosition(armPosDn);
//        gripper.setPosition(0);

        waitForStart();
        while (opModeIsActive()) {
            resetZero.setPosition(0);
//           leftIntake.setPower(1);
//           rightIntake.setPower(-1);
//            sliderRight.setPosition(0);
//            sliderLeft.setPosition(1);
            if (gamepad1.a) {
                sliderLeft.setPosition(1 - sliderPosUp);
                sliderRight.setPosition(sliderPosUp);
                sleep(1000);
                leftArm.setPosition(armCyclePosUp);
                rightArm.setPosition(armCyclePosUp);
                sleep(1000);
                sliderLeft.setPosition(1 - sliderPosDn);
                sliderRight.setPosition(sliderPosDn);
            }

            if (gamepad1.b) {
                sliderLeft.setPosition(1 - sliderMedPosUp);
                sliderRight.setPosition(sliderMedPosUp);
                sleep(1000);
                leftArm.setPosition(armPosMedUp);
                rightArm.setPosition(armPosMedUp);

            }

            if (gamepad1.dpad_up) {
                leftArm.setPosition(leftArm.getPosition() + 0.0001);
                rightArm.setPosition(rightArm.getPosition() + 0.0001);
            }

            if (gamepad1.dpad_down) {
                leftArm.setPosition(leftArm.getPosition() - 0.0001);
                rightArm.setPosition(rightArm.getPosition() - 0.0001);
            }
            telemetry.addData("left value", leftArm.getPosition());
            telemetry.addData("right value", rightArm.getPosition());
            telemetry.update();
        }
    }
}