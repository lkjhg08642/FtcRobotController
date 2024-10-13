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

import java.util.HashMap;
import java.util.List;

@Disabled
public class PropDetection extends LinearOpMode {
    private final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private final String[] LABELS = {"prop"};
    private HashMap<int[], String> positions;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public PropDetection(String modelAsset, WebcamName webcam, String label) {
        LABELS[0] = label;
        initCamera(webcam, false);
    }

    public PropDetection(String modelAsset, HashMap<int[], String> locations, WebcamName webcam) {
        positions = locations;
        initCamera(webcam, false);
    }

    public PropDetection(String modelAsset, HashMap<int[], String> locations, WebcamName webcam, boolean useAprilTags){
        positions = locations;
        initCamera(webcam, useAprilTags);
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


    public void initCamera(WebcamName webcam, boolean useAprilTags) {
        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(webcam);
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.setCameraResolution(new Size(640, 480));
        builder.enableLiveView(false);

        if (useAprilTags) {
            initAprilTag();
            builder.addProcessor(aprilTag);
        }

        visionPortal = builder.build();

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
