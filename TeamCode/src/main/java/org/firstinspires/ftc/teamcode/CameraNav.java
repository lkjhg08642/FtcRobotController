package org.firstinspires.ftc.teamcode;


import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.teamcode.cameraclasses.RealWorldCoordinates;
import org.firstinspires.ftc.teamcode.cameraclasses.SampleDetector;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

@Disabled
public class CameraNav extends LinearOpMode {
    private final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private RealWorldCoordinates converter;
    private SampleDetector detector;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public CameraNav(WebcamName webcam) {

        initCamera(webcam, true);
    }

    public CameraNav(WebcamName webcam, boolean useDetector){
        initCamera(webcam, useDetector);
        converter = new RealWorldCoordinates();
    }

    private void initAprilTag() {
        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(626.909f, 626.909f, 426.007, 236.834)
                .build();
    }


    public void initCamera(WebcamName webcam, boolean useDetector) {
        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(webcam);
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.setCameraResolution(new Size(864, 480));


        builder.enableLiveView(false);

        detector = new SampleDetector();
        builder.addProcessor(detector);

        initAprilTag();
        builder.addProcessor(aprilTag);

        builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);

        visionPortal = builder.build();

    }

    public List<SampleDetector.AnalyzedStone> getDetectedSamples() {
        List<SampleDetector.AnalyzedStone> detectedSamples = detector.getClientStoneList();
        return detectedSamples;
        
    }

    public List<double[]> getRealWorldSampleLocations(double depth, double yaw) {
        List<double[]> actualCoords = new ArrayList<>();
        List<SampleDetector.AnalyzedStone> samples = getDetectedSamples();
        for (SampleDetector.AnalyzedStone sample : samples) {
            actualCoords.add(converter.convertToRealWorldCoordinates(sample.getX(), sample.getY(), depth, yaw));
        }
        return actualCoords;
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

    public List<AprilTagDetection> getftcPoseX () {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        return currentDetections;
    }

    public static AprilTagLibrary getCenterStageTagLibrary() {
        return (new AprilTagLibrary.Builder()).addTag(1, "BlueAllianceLeft", 2.0, new VectorF(60.25F, 41.41F, 4.0F), DistanceUnit.INCH, new Quaternion(0.3535534F, -0.6123724F, 0.6123724F, -0.3535534F, 0L)).addTag(2, "BlueAllianceCenter", 2.0, new VectorF(60.25F, 35.41F, 4.0F), DistanceUnit.INCH, new Quaternion(0.3535534F, -0.6123724F, 0.6123724F, -0.3535534F, 0L)).addTag(3, "BlueAllianceRight", 2.0, new VectorF(60.25F, 29.41F, 4.0F), DistanceUnit.INCH, new Quaternion(0.3535534F, -0.6123724F, 0.6123724F, -0.3535534F, 0L)).addTag(4, "RedAllianceLeft", 2.0, new VectorF(60.25F, -29.41F, 4.0F), DistanceUnit.INCH, new Quaternion(0.3535534F, -0.6123724F, 0.6123724F, -0.3535534F, 0L)).addTag(5, "RedAllianceCenter", 2.0, new VectorF(60.25F, -35.41F, 4.0F), DistanceUnit.INCH, new Quaternion(0.3535534F, -0.6123724F, 0.6123724F, -0.3535534F, 0L)).addTag(6, "RedAllianceRight", 2.0, new VectorF(60.25F, -41.41F, 4.0F), DistanceUnit.INCH, new Quaternion(0.3535534F, -0.6123724F, 0.6123724F, -0.3535534F, 0L)).addTag(7, "RedAudienceWallLarge", 5.0, new VectorF(-70.25F, -40.625F, 5.5F), DistanceUnit.INCH, new Quaternion(0.5F, -0.5F, -0.5F, 0.5F, 0L)).addTag(8, "RedAudienceWallSmall", 2.0, new VectorF(-70.25F, -35.125F, 4.0F), DistanceUnit.INCH, new Quaternion(0.5F, -0.5F, -0.5F, 0.5F, 0L)).addTag(9, "BlueAudienceWallSmall", 2.0, new VectorF(-70.25F, 35.125F, 4.0F), DistanceUnit.INCH, new Quaternion(0.5F, -0.5F, -0.5F, 0.5F, 0L)).addTag(10, "BlueAudienceWallLarge", 5.0, new VectorF(-70.25F, 40.625F, 5.5F), DistanceUnit.INCH, new Quaternion(0.5F, -0.5F, -0.5F, 0.5F, 0L)).build();
    }

    @Override
    public void runOpMode() throws InterruptedException {

    }
}
