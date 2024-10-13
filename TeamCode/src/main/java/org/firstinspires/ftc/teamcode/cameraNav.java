package org.firstinspires.ftc.teamcode;


import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Disabled
public class cameraNav extends LinearOpMode {
    private final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private SampleDetector detector;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public cameraNav(WebcamName webcam) {

        initCamera(webcam, true);
    }

    public cameraNav(WebcamName webcam, boolean useDetector){
        initCamera(webcam, useDetector);
    }

    private void initAprilTag() {
        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(814.854, 814.854, 330.682, 231.162)
                .build();
    }


    public void initCamera(WebcamName webcam, boolean useDetector) {
        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(webcam);
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.setCameraResolution(new Size(640, 480));
        builder.enableLiveView(false);

        detector = new SampleDetector();
        builder.addProcessor(detector);

        initAprilTag();
        builder.addProcessor(aprilTag);

        visionPortal = builder.build();

    }

    public void getDetectedSamples() {
        List<SampleDetector.AnalyzedStone> detectedSamples = detector.getClientStoneList();
        for (SampleDetector.AnalyzedStone sample : detectedSamples)
            telemetry.addLine(sample.toString());
    }

    public boolean canSeeAprilTag(int id) {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections)
            if (detection.id == id)
                return true;
        return false;
    }

    public double ftcPoseX (int id) {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections)
            if (detection.id == id)
                return detection.ftcPose.x;
        return 0.0;
    }

    @Override
    public void runOpMode() throws InterruptedException {

    }
}
