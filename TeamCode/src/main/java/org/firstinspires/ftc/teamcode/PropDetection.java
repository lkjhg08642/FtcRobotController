package org.firstinspires.ftc.teamcode;


import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.tfod.Recognition;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.tfod.TfodProcessor;

import java.util.HashMap;
import java.util.List;

@Disabled
public class PropDetection extends LinearOpMode {
    private final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private final String TFOD_MODEL_ASSET;
    private final String[] LABELS = {"prop"};
    private HashMap<int[], String> positions;
    private TfodProcessor tfod;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public PropDetection(String modelAsset, WebcamName webcam, String label) {
        TFOD_MODEL_ASSET = modelAsset;
        LABELS[0] = label;
        initCamera(webcam, false);
    }

    public PropDetection(String modelAsset, HashMap<int[], String> locations, WebcamName webcam) {
        TFOD_MODEL_ASSET = modelAsset;
        positions = locations;
        initCamera(webcam, false);
    }

    public PropDetection(String modelAsset, HashMap<int[], String> locations, WebcamName webcam, boolean useAprilTags){
        TFOD_MODEL_ASSET = modelAsset;
        positions = locations;
        initCamera(webcam, useAprilTags);
    }

    private void initTfod() {
        // Create the TensorFlow processor by using a builder.
        tfod = new TfodProcessor.Builder()
                .setModelAssetName(TFOD_MODEL_ASSET)
                .setModelLabels(LABELS)
                .build();

    }   // end method initTfod()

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
        initTfod();
        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(webcam);
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.setCameraResolution(new Size(640, 480));
        builder.enableLiveView(false);

        builder.addProcessor(tfod);

        if (useAprilTags) {
            initAprilTag();
            builder.addProcessor(aprilTag);
        }

        visionPortal = builder.build();
        tfod.setMinResultConfidence(0.65f);

    }

    
    public String locationOfProp() {

        List<Recognition> currentRecognitions = tfod.getRecognitions();
        //telemetry.addData("# Objects Detected", currentRecognitions.size());

        // Step through the list of recognitions and display info for each one.
        for (Recognition recognition : currentRecognitions) {
            double x = (recognition.getLeft() + recognition.getRight()) / 2 ;
            double y = (recognition.getTop()  + recognition.getBottom()) / 2 ;
            for (int[] coordinate : positions.keySet()) {
                if ((coordinate[0] - 50 <= x && x <= coordinate[0] + 50) && (coordinate[1] - 50 <= y && y <= coordinate[1] + 50)) {
                    return positions.get(coordinate);
                }
            }
//
//            telemetry.addData(""," ");
//            telemetry.addData("Image", "%s (%.0f %% Conf.)", recognition.getLabel(), recognition.getConfidence() * 100);
//            telemetry.addData("- Position", "%.0f / %.0f", x, y);
        }   // end for() loop

        return null;
    }

    public double xLocation() {
        List<Recognition> currentRecognitions = tfod.getRecognitions();
        //telemetry.addData("# Objects Detected", currentRecognitions.size());

        double closest = 800;
        // Step through the list of recognitions and display info for each one.
        for (Recognition recognition : currentRecognitions) {
            double x = (recognition.getLeft() + recognition.getRight()) / 2;
            if (Math.abs(320 - x) < closest) closest = x;
        }

        return closest;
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
