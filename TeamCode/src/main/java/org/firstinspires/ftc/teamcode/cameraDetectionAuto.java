package org.firstinspires.ftc.teamcode;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;
import org.openftc.easyopencv.OpenCvWebcam;

import java.util.Arrays;
import java.util.List;

@Autonomous (name = "baseAuto")
public class cameraDetectionAuto extends LinearOpMode {
    private VisionPortal visionPortal;
    Center_Stage pipeline;
    OpenCvWebcam webcam;
    int cameraMonitorViewId;

    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    /**
     * {@link #aprilTag} is the variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;

    /**
     * {@link #visionPortal} is the variable to store our instance of the vision portal.
     */

    @Override
    public void runOpMode() throws InterruptedException {
        initCamera();
        waitForStart();

        if (opModeIsActive()) {
//            isCentered(2);
//            sleep(5000);
            sleep(1000);
            //telemetry.addData("pos", Center_Stage.location);
            telemetry.update();
            sleep(2000);

        }
    }

    private void initCamera() {

        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                .setLensIntrinsics(814.854, 814.854, 330.682, 231.162)

                // ... these parameters are fx, fy, cx, cy.

                .build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the camera (webcam vs. built-in RC phone camera).
        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "webcam"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        // Choose a camera resolution. Not all cameras support all resolutions.
        builder.setCameraResolution(new Size(640, 480));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        builder.enableCameraMonitoring(true);

        // Set the stream format; MJPEG uses less bandwidth than default YUY2.
        //builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);

        // Choose whether or not LiveView stops if no processors are enabled.
        // If set "true", monitor shows solid orange screen if no processors enabled.
        // If set "false", monitor shows camera view without annotations.
        builder.setAutoStopLiveView(false);

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

        // Disable or re-enable the aprilTag processor at any time.
        visionPortal.setProcessorEnabled(aprilTag, true);

        cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "webcam"), cameraMonitorViewId);
        pipeline = new Center_Stage();
        webcam.setPipeline(pipeline);

        webcam.setMillisecondsPermissionTimeout(2500); // Timeout for obtaining permission is configurable. Set before opening.
        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(320, 240, OpenCvCameraRotation.UPRIGHT);
            }

            @Override
            public void onError(int errorCode) {
            }
        });

    }   // end method initAprilTag()

    private boolean isCentered(double id) {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
            if ((detection.ftcPose.x > -3 && detection.ftcPose.x < 3) && (detection.ftcPose.yaw < 5 && detection.ftcPose.yaw > -5)) {
                telemetry.addLine(String.format("\n==== Actual centered (ID %d)", detection.id));
                if (detection.id == id) return true;
            }
        }   // end for() loop
        return false;
    }   // end method telemetryAprilTag()

    public static class Center_Stage extends OpenCvPipeline {
        double rightVal;
        double leftVal;

        double middleRed;
        double middleBlue;
        double rightRed;
        double rightBlue;

        public enum Location {
            Left,
            Middle,
            Right
        }

        // top left and bottom right corners
        static final Rect middleROI = new Rect(
                new Point(50, 150),
                new Point(250, 350));

        static final Rect rightROI = new Rect(
                new Point(400, 150),
                new Point(600, 350));

        public static Location location;

        Scalar lowRed = new Scalar(0, 0, 100);
        Scalar highRed = new Scalar(80, 90, 255);

        Scalar lowBlue = new Scalar(120, 45, 10);
        Scalar highBlue = new Scalar(255, 100, 50);


        @Override
        public Mat processFrame(Mat mat) {
            Core.inRange(mat, lowRed, highRed, mat);
            Mat subMatMiddle = mat.submat(middleROI);
            middleRed = (Core.sumElems(subMatMiddle).val[0] / middleROI.area() / 255) * 100;
            Core.inRange(mat, lowBlue, highBlue, mat);
            subMatMiddle = mat.submat(middleROI);
            middleBlue = (Core.sumElems(subMatMiddle).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(mat, lowRed, highRed, mat);
            Mat subMatRight = mat.submat(rightROI);
            rightRed = (Core.sumElems(subMatRight).val[0] / rightROI.area() / 255) * 100;
            Core.inRange(mat, lowBlue, highBlue, mat);
            subMatRight = mat.submat(rightROI);
            rightBlue = (Core.sumElems(subMatRight).val[0] / rightROI.area() / 255) * 100;

            Object [][] results = {{Location.Middle, middleRed}, {Location.Middle, middleBlue}, {Location.Right, rightRed}, {Location.Right,rightBlue}};
            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));

            if ((double)results[0][1] < 0.15){
                location = Location.Left;
            }else{
                location = (Location) results[0][0];
            }
            return null;
        }
    }
}