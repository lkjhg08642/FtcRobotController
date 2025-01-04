package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "slides testing")
public class slideTesting extends OpMode {
    DcMotorEx bottomSlide;
    DcMotorEx topSlide;
    @Override
    public void init() {
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        topSlide = hardwareMap.get(DcMotorEx.class, "topSlideMotor");

        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        bottomSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        topSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        bottomSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        topSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        telemetry.addData("bottom slide pos", bottomSlide.getCurrentPosition());
        telemetry.addData("top slide pos", topSlide.getCurrentPosition());
        telemetry.addData("bottom motor power", bottomSlide.getPower());
        telemetry.addData("top motor power", topSlide.getPower());
        telemetry.update();

        bottomSlide.setTargetPosition(2000);
        topSlide.setTargetPosition(2000);
        bottomSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        topSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomSlide.setVelocity(4000);
        topSlide.setVelocity(4000);
    }

}
