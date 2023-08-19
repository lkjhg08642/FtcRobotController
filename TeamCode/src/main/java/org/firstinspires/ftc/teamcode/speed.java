package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "servoTesting")
public class speed extends LinearOpMode {
    Servo slides;

    @Override
    public void runOpMode() {
        Servo slides = hardwareMap.servo.get("slides");
        double slidesPos = 0;
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.dpad_up){
                slides.setPosition(0.33);
                //slidesPos = slidesPos + 0.0001;
            }else if (gamepad1.dpad_down){
                slides.setPosition(0);
                //slidesPos = slidesPos - 0.0001;
            }
            //slides.setPosition(slidesPos);
            telemetry.addData("servo pos", slidesPos);
            telemetry.update();
        }
    }
}