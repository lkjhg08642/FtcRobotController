package org.firstinspires.ftc.teamcode;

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
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;
import org.openftc.easyopencv.OpenCvWebcam;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

@Autonomous (name = "baseAuto")
public class cameraDetectionAuto extends LinearOpMode {
    private VisionPortal visionPortal;

    Center_Stage pipeline;
    OpenCvWebcam camera;
    WebcamName webcam;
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
        initPipeline();
        waitForStart();

        if (opModeIsActive()) {
            telemetry.addData("location", pipeline.location);
            telemetry.addData("average saturation", globalValues.averageSaturation);
            telemetry.update();
            sleep(1000);
//            initAprilTag();
//            while (!isCentered(1) && opModeIsActive()) {
//                telemetryAprilTag();
//                telemetry.update();
//            }

        }
    }

    private void initPipeline() {

        cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        webcam = hardwareMap.get(WebcamName.class, "webcam");
        camera = OpenCvCameraFactory.getInstance().createWebcam(webcam, cameraMonitorViewId);
        pipeline = new Center_Stage();
        camera.setPipeline(pipeline);

        camera.setMillisecondsPermissionTimeout(2500); // Timeout for obtaining permission is configurable. Set before opening.
        camera.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                camera.startStreaming(320, 240, OpenCvCameraRotation.UPRIGHT);
            }

            @Override
            public void onError(int errorCode) {
            }
        });

    }

    private void initAprilTag() {
        //Create the AprilTag processor.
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
        builder.enableLiveView(false);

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
    }

    private void telemetryAprilTag() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null) {
                telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
                if ((detection.ftcPose.x > -3 && detection.ftcPose.x < 3) && (detection.ftcPose.yaw < 5 && detection.ftcPose.yaw > -5)) {
                    telemetry.addLine(String.format("\n==== Actual centered (ID %d)", detection.id));
                }
                telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            } else {
                telemetry.addLine(String.format("\n==== (ID %d) Unknown", detection.id));
                telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detection.center.x, detection.center.y));
            }
        }   // end for() loop

        // Add "key" information to telemetry
        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
        telemetry.addLine("RBE = Range, Bearing & Elevation");

    }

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

    public static class globalValues {
        public static double averageSaturation = 0;
    }

    public static class Center_Stage extends OpenCvPipeline {
        Mat mat = new Mat();
        Mat returnMat = new Mat();
        Mat input = new Mat();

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
                new Point(60, 100),
                new Point(110, 145));

        static final Rect rightROI = new Rect(
                new Point(225, 100),
                new Point(275, 150));

        static final Rect fullSquare = new Rect(
                new Point(0, 100),
                new Point(320, 280));

        public Location location;
        @Override
        public Mat processFrame(Mat orgInput) {

            //Core.flip(orgInput, input, 0);

            Scalar lowBlue = new Scalar(0, 0, 90);
            Scalar highBlue = new Scalar(85, 115, 165);
            Scalar lowRed = new Scalar(90,0,0);
            Scalar highRed = new Scalar(255,92,98);
            Scalar COLOR = new Scalar(100,100,100);

            Imgproc.cvtColor(orgInput, mat, Imgproc.COLOR_RGBA2RGB);
            Imgproc.cvtColor(mat, input, Imgproc.COLOR_RGB2HSV);

            globalValues.averageSaturation = (Core.sumElems(input).val[1] / fullSquare.area());

//            Core.inRange(mat, lowRed, highRed, returnMat);
//            Mat subMatMiddleRed = mat.submat(middleROI);
//            middleRed = (Core.sumElems(subMatMiddleRed).val[0] / middleROI.area() / 255) * 100;
//
//            Core.inRange(mat,lowBlue, highBlue, returnMat);
//            Mat subMatMiddleBlue = mat.submat(middleROI);
//            middleBlue = (Core.sumElems(subMatMiddleBlue).val[0] / middleROI.area() / 255) * 100;
//
//            Core.inRange(input, lowRed, highRed, returnMat);
//            Mat subMatRightRed = returnMat.submat(rightROI);
//            rightRed = (Core.sumElems(subMatRightRed).val[0] / rightROI.area() / 255) * 100;
//
//            Core.inRange(input, lowBlue, highBlue, returnMat);
//            Mat subMatRightBlue = returnMat.submat(rightROI);
//            rightBlue = (Core.sumElems(subMatRightBlue).val[0] / rightROI.area() / 255) * 100;
//
//            Object [][] results = {{Location.Middle, middleRed}, {Location.Middle, middleBlue}, {Location.Right, rightRed}, {Location.Right,rightBlue}};
//            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));
//
//            if ((double)results[0][1] < 2){
//                location = Location.Left;
//            }else{
//                location = (Location) results[0][0];
//            }

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    new Point(60, 100),
                    new Point(110, 145),
                    COLOR, // The color the rectangle is drawn in
                    2); // Thickness of the rectangle lines

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    new Point(225, 100),
                    new Point(275, 150),
                    COLOR, // The color the rectangle is drawn in
                    2);
            return input;
        }
    }
}