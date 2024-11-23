package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.UltrasonicSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;


@TeleOp(name = "Prototype")
public class protoypeTests extends OpMode {
    private DcMotorEx leftMotor, rightMotor;
    // Servos
    Servo outtakeClaw;
    final double clawOpen = 0;
    final double clawClosed = 0.17;


    DistanceSensor distance;
    ColorSensor colorSensor;
    ColorRangeSensor colorRangeSensor;

    WebcamName webcam;
    cameraNav camera;

    AnalogInput ultra;
    @Override
    public void init() {
        // Init'
        leftMotor = hardwareMap.get(DcMotorEx.class, "topSlideMotor");
        rightMotor = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        //rightMotor.setDirection(DcMotor.Direction.REVERSE);
        leftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftMotor.getZeroPowerBehavior();

        //webcam = hardwareMap.get(WebcamName.class, "Webcam 1");
        //camera = new cameraNav(webcam, true);

       // ultra = hardwareMap.analogInput.get("ultrasonic");
        //distance = hardwareMap.get(DistanceSensor.class, "distance");

        //colorSensor = hardwareMap.get(ColorSensor.class, "Color Sensor");
        //colorRangeSensor = hardwareMap.get(ColorRangeSensor.class, "Color Sensor");

//        outtakeClaw = hardwareMap.servo.get("outtakeClaw");
//        outtakeClaw.setDirection(Servo.Direction.REVERSE);
//        // outtakeClaw.setPosition(clawOpen);
        //colorSensor.enableLed(false);
    }

    @Override
    public void loop() {

        leftMotor.setPower(gamepad1.right_stick_y * 0.7);
        rightMotor.setPower(gamepad1.right_stick_y * 0.7);
//        colorSensor.enableLed(false);

//        if (gamepad1.dpad_up)
//            outtakeClaw.setPosition(clawOpen/*outtakeClaw.getPosition() + 0.001*/);
//        if (gamepad1.dpad_down)
//            outtakeClaw.setPosition(clawClosed/*outtakeClaw.getPosition() - 0.001*/);

//        List<SampleDetector.AnalyzedStone> detectedSamples = camera.getDetectedSamples();
//        telemetry.addLine("samples start");
//        for (SampleDetector.AnalyzedStone sample : detectedSamples)
//            telemetry.addLine(sample.toString());

        // wow change led color on gamepad (test)
        /*if (detectedSamples.size() > 0)
            switch (detectedSamples.get(0).color) {
                case "Blue":
                    gamepad1.setLedColor(0, 0, 255, -1);
                    break;
                case "Red":
                    gamepad1.setLedColor(255, 0, 0, -1);
                    break;
                case "Yellow":
                    gamepad1.setLedColor(255, 255, 0, -1);
                    break;
            }*/
//        else
//            gamepad1.setLedColor(255, 255, 255, 5000);

//        telemetry.addLine("Samples finish");
//        List<AprilTagDetection> detectedTags = camera.getftcPoseX();
//        telemetry.addLine("apriltag start");
//        for (AprilTagDetection aprilTag : detectedTags) {
//            String line = String.format("ID: %d | (x: %.2f, y: %.2f, z: %.2f)", aprilTag.id, aprilTag.ftcPose.x, aprilTag.ftcPose.y, aprilTag.ftcPose.z);
//            telemetry.addLine(line);
//        }

//        telemetry.addData("Claw Pos:", outtakeClaw.getPosition());

        // color sensor ---
//        telemetry.addData("rgb value: ", colorSensor.red() + " " +colorSensor.green() +  " "+ colorSensor.blue());
//
//        int[] sampleRGB = {colorSensor.red(),colorSensor.green(), colorSensor.blue()};
//        SampleColor sampleColor = SampleColor.NONE;
//        // Color detection of sample
//        if (sampleRGB[0] > 30 && sampleRGB[1] > 35) {
//            sampleColor = SampleColor.YELLOW;
//            gamepad1.setLedColor(200, 150, 0, -1);
//        } else if (sampleRGB[0] > 30 && sampleRGB[1] < 35) {
//            sampleColor = SampleColor.RED;
//            gamepad1.setLedColor(150, 0, 0, -1);
//        } else if (sampleRGB[1] > 20) {
//            sampleColor = SampleColor.BLUE;
//            gamepad1.setLedColor(0, 0, 150, -1);
//        } else {
//            sampleColor = SampleColor.NONE;
//            gamepad1.setLedColor(255, 255, 255, -1);
//        }
//
//        telemetry.addData("SAMPLE COLOR:", sampleColor);

        //double distance = ((ultra.getVoltage() / (3.3 / 1024) * 6) - 300) / 10;
        telemetry.addData("ticks of slides:", leftMotor.getCurrentPosition());
        telemetry.addData("power behavior", leftMotor.getZeroPowerBehavior());
        telemetry.addData("joystick power:", gamepad1.right_stick_y);
        telemetry.update();
    }

}

enum SampleColor {
    RED, BLUE, YELLOW, NONE
}