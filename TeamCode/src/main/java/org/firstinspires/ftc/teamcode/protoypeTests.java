package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;


@TeleOp(name = "Prototype")
public class protoypeTests extends OpMode {

    // Servos
    Servo outtakeClaw;
    final double clawOpen = 0;
    final double clawClosed = 0.17;

    SampleDetectionPipeline newStuff;
    OpenCVInit pipeline;

    WebcamName webcam;
    cameraNav camera;

    @Override
    public void init() {
//        newStuff = new SampleDetectionPipeline();
//
//        pipeline = new OpenCVInit(newStuff, hardwareMap, "Webcam 1");
         webcam = hardwareMap.get(WebcamName.class, "Webcam 1");

         camera = new cameraNav(webcam, true);

        outtakeClaw = hardwareMap.servo.get("outtakeClaw");
        outtakeClaw.setDirection(Servo.Direction.REVERSE);
//        // outtakeClaw.setPosition(clawOpen);
    }

    @Override
    public void loop() {

        if (gamepad1.dpad_up) outtakeClaw.setPosition(clawOpen/*outtakeClaw.getPosition() + 0.001*/);
        if (gamepad1.dpad_down) outtakeClaw.setPosition(clawClosed/*outtakeClaw.getPosition() - 0.001*/);
//        for (SampleDetectionPipeline.AnalyzedStone stone : stuff.getDetectedStones()) {
//            telemetry.addLine(stone.x + " "+stone.y + " " + stone.color + " "+ stone.angle);
//        }
//        for (SampleDetectionPipeline.AnalyzedStone stone : newStuff.getDetectedStones()) {
//            telemetry.addLine(stone.toString());
//        }

        List<SampleDetector.AnalyzedStone> detectedSamples = camera.getDetectedSamples();
        telemetry.addLine("samples start");
        for (SampleDetector.AnalyzedStone sample : detectedSamples)
            telemetry.addLine(sample.toString());
        telemetry.addLine("Samples finish");
        List<AprilTagDetection> detectedTags = camera.getftcPoseX();
        telemetry.addLine("apriltag start");
        for (AprilTagDetection aprilTag : detectedTags) {
            String line = String.format("ID: %d | (x: %.2f, y: %.2f, z: %.2f)", aprilTag.id, aprilTag.ftcPose.x, aprilTag.ftcPose.y, aprilTag.ftcPose.z);
            telemetry.addLine(line);
        }

        telemetry.addData("Claw Pos:", outtakeClaw.getPosition());
        telemetry.update();
    }
}
