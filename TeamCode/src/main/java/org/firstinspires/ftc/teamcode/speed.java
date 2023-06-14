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
        Servo armServo = hardwareMap.servo.get("armServo");
        Servo clawServo = hardwareMap.servo.get("clawServo");


        //Variables
        double sliderPosUp = 0.475;
        double sliderMedPosUp = 0.3;
        double sliderPosDn = 0.05;

        double armPosUp = 0.475;
        double armPosMedUp = 0.615;
        double armLowPosUp = 0.7275;
        double armPosDn = 0.012;
        double armCyclePosUp = 0.84;
        double armCyclePosDn = 0.8;

        //Init Servo Position
//        sliderLeft.setPosition(1 - sliderPosDn);
//        sliderRight.setPosition(sliderPosDn);
//        leftArm.setPosition(armPosDn);
//        rightArm.setPosition(armPosDn);
//        gripper.setPosition(0);
        armServo.setPosition(0);
        clawServo.setPosition(0);

        waitForStart();
        while (opModeIsActive()) {
//          resetZero.setPosition(0);
//           leftIntake.setPower(1);
//           rightIntake.setPower(-1);
//            sliderRight.setPosition(0);
//            sliderLeft.setPosition(1);
        }
    }
}