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
    ColorRangeSensor colorRangeSensor;
    enum SampleColor {
        RED, BLUE, YELLOW, NONE
    }
    teleop.SampleColor sampleColor = teleop.SampleColor.NONE;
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

        colorRangeSensor = hardwareMap.get(ColorRangeSensor.class, "ColorSensor");
        colorRangeSensor.enableLed(true);
    }

    @Override
    public void loop() {
        checkForSampleColor();
//        telemetry.addData("bottom slide pos", bottomSlide.getCurrentPosition());
//        telemetry.addData("top slide pos", topSlide.getCurrentPosition());
//        telemetry.addData("bottom motor power", bottomSlide.getPower());
//        telemetry.addData("top motor power", topSlide.getPower());

        telemetry.addData("Sample Distance (CM):", colorRangeSensor.getDistance(DistanceUnit.CM));
        telemetry.addData("Sample Distance (MM):", colorRangeSensor.getDistance(DistanceUnit.MM));
        telemetry.addData("Sample color:", sampleColor);
        telemetry.addData("(r, g, b):", colorRangeSensor.red() + ", " + colorRangeSensor.green() + ", " + colorRangeSensor.blue());
//        if (gamepad1.dpad_up){
//            topSlide.setTargetPosition(1000);
//            bottomSlide.setTargetPosition(1000);
//            topSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//            bottomSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//            topSlide.setPower(1);
//            topSlide.setPower(1);
//        }
        telemetry.update();
    }

    public void checkForSampleColor() {
        if (colorRangeSensor.getDistance(DistanceUnit.CM) <= ConstantValues.COLOR_SENSOR_DISTANCE) {
            int[] sampleRGB = {colorRangeSensor.red(), colorRangeSensor.green(), colorRangeSensor.blue()};
            // Color detection of sample
            if (sampleRGB[0] > ConstantValues.COLOR_RED_THRESHOLD_FOR_YELLOW) {
                sampleColor = teleop.SampleColor.YELLOW;
                gamepad1.setLedColor(200, 150, 0, -1);
            } else if (sampleRGB[0] > ConstantValues.COLOR_RED_THRESHOLD_FOR_RED) {
                sampleColor = teleop.SampleColor.RED;
                gamepad1.setLedColor(150, 0, 0, -1);
            } else {
                sampleColor = teleop.SampleColor.BLUE;
                gamepad1.setLedColor(0, 0, 150, -1);
            }
        } else {
            sampleColor = teleop.SampleColor.NONE;
            gamepad1.setLedColor(255, 255, 255, -1);
        }
    }

}
