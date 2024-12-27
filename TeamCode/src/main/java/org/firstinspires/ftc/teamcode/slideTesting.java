package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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

        if (gamepad1.dpad_up){
            topSlide.setTargetPosition(1000);
            bottomSlide.setTargetPosition(1000);
            topSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            bottomSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            topSlide.setPower(1);
            topSlide.setPower(1);
        }
        telemetry.update();
    }

}
