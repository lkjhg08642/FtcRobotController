package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "servoTesting")
public class speed extends LinearOpMode {
    Servo sliderRight;
    Servo sliderLeft;
    Servo leftOrm;
    Servo rightOrm;

    @Override
    public void runOpMode() {
        CRServo leftIntake = hardwareMap.crservo.get("leftIntake");
        CRServo rightIntake = hardwareMap.crservo.get("rightIntake");
        sliderRight = hardwareMap.servo.get("sliderRight");
        sliderLeft = hardwareMap.servo.get("sliderLeft");
        leftOrm = hardwareMap.servo.get("leftOrm");
        rightOrm = hardwareMap.servo.get("rightOrm");
        rightOrm.setDirection(Servo.Direction.REVERSE);

        leftOrm.setPosition(0);
        rightOrm.setPosition(0);

        sliderLeft.setPosition(1-0.05);
        sliderRight.setPosition(0.05);

        waitForStart();
        while (opModeIsActive()) {
//           leftIntake.setPower(1);
//           rightIntake.setPower(-1);
//            sliderRight.setPosition(0);
//            sliderLeft.setPosition(1);
            if (gamepad1.triangle) {
                leftOrm.setPosition(0.4);
                rightOrm.setPosition(0.4);
            }
            if (gamepad1.dpad_up) {
                leftOrm.setPosition(leftOrm.getPosition() + 0.001);
                rightOrm.setPosition(rightOrm.getPosition() + 0.001);
            }
            if (gamepad1.dpad_down) {
                leftOrm.setPosition(leftOrm.getPosition() - 0.001);
                rightOrm.setPosition(rightOrm.getPosition() - 0.001);
            }
            telemetry.addData("left value", leftOrm.getPosition());
            telemetry.addData("right value", rightOrm.getPosition());
            telemetry.update();
        }
    }
}