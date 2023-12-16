package org.firstinspires.ftc.teamcode;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Size;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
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
import java.util.List;

@Autonomous (name = "blueBackStage")
public class blueBackStage extends LinearOpMode {
    private VisionPortal visionPortal;
    cameraDetectionAuto.Center_Stage pipeline;
    OpenCvWebcam camera;
    WebcamName webcam;
    int cameraMonitorViewId;

    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    private AprilTagProcessor aprilTag;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx leftSlide;
    DcMotorEx rightSlide;

    DcMotor[] allMotors;

    Servo rightArm;
    Servo iio;
    Servo flapper;

    double armsDown = 0.01;
    double armsUp = 0.4;
    double slidesUpLow = 240;
    double slidesUpMedium = 480;
    double slidesDown = 0;

    int id = 1;

    @Override
    public void runOpMode() throws InterruptedException {
        initPipeline();

        PigeonConfig drive = new PigeonConfig(hardwareMap);
        TwoWheelTrackingLocalizer locator = new TwoWheelTrackingLocalizer(hardwareMap, drive);

        topLeft = hardwareMap.get(DcMotorEx.class,"topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class,"bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class,"topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class,"bottomRight");

        leftSlide = hardwareMap.get(DcMotorEx.class, "leftSlide");
        rightSlide = hardwareMap.get(DcMotorEx.class, "rightSlide");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        leftSlide.setDirection(DcMotor.Direction.REVERSE);

        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

         allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, leftSlide, rightSlide};

        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        rightArm = hardwareMap.servo.get("rightArm");
        flapper = hardwareMap.servo.get("flapper");
        iio = hardwareMap.servo.get("iio");

        iio.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        rightArm.setPosition(armsDown);

        Pose2d startingPosition = new Pose2d(-63.75,18.5, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
            .splineTo(new Vector2d(-34,12), Math.toRadians(300))
            .waitSeconds(1)
            .lineToLinearHeading(new Pose2d(-42, 49.25, Math.toRadians(89)))
            .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .lineTo(new Vector2d(-32.5,19))
                .back(2)
                .lineToLinearHeading(new Pose2d(-42, 49.25, Math.toRadians(89)))
                .build();

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
                .lineTo(new Vector2d(-40,31))
                .back(5)
                .lineToLinearHeading(new Pose2d(-42, 49.25, Math.toRadians(89)))
                .build();



        waitForStart();
        if (opModeIsActive()) {
            if (pipeline.location == cameraDetectionAuto.Center_Stage.Location.Left) {
                drive.followTrajectorySequence(left);
                initAprilTag();
                id = 1;
            }
            else if (pipeline.location == cameraDetectionAuto.Center_Stage.Location.Middle) {
                drive.followTrajectorySequence(middle);
                initAprilTag();
                id = 2;
            }
            else {
                drive.followTrajectorySequence(right);
                initAprilTag();
                id = 3;
            }
            while (!isCentered(1) && opModeIsActive()) {
                move_or_stop(0.2);
                telemetry.addData("angle", Math.toDegrees(locator.getHeading()));
                telemetry.update();
            }
            move_or_stop(0);

            TrajectorySequence deposit = drive.trajectorySequenceBuilder(new Pose2d(locator.getPoseEstimate().getX(), locator.getPoseEstimate().getY(), locator.getHeading()))
                    .lineToLinearHeading(new Pose2d(locator.getPoseEstimate().getX() - 4, locator.getPoseEstimate().getY(), Math.toRadians((89))))
                    .addTemporalMarker(() -> moveSlides(slidesUpMedium,0.7))
                    .waitSeconds(1)
                    .addTemporalMarker(() -> rightArm.setPosition(0.4))
                    .waitSeconds(1)
                    .addTemporalMarker(() -> iio.setPosition(0))
                    .waitSeconds(1)
                    .strafeTo(new Vector2d(-59.25, 51.5))
                    .UNSTABLE_addTemporalMarkerOffset(0.5, () -> rightArm.setPosition(0))
                    .forward(2)
                    .UNSTABLE_addTemporalMarkerOffset(0,() -> moveSlides(slidesDown, 0.7))
                    .turn(180)
                    .build();

            drive.followTrajectorySequence(deposit);
//            isCentered(2);
//            sleep(5000);
            //sleep(1000);
            //telemetry.addData("pos", Center_Stage.location);
            telemetry.update();
            sleep(2000);

        }
    }

    private void move_or_stop(double power) {
        bottomLeft.setPower(power * 1.25);
        topLeft.setPower(-power);
        bottomRight.setPower(-power);
        topRight.setPower(power * 1.25);
    }

    public void moveSlides(double moveVal, double power) {
        leftSlide.setTargetPosition((int) moveVal);
        rightSlide.setTargetPosition((int) moveVal);
        leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftSlide.setPower(power);
        rightSlide.setPower(power);
    }

    private void initPipeline() {

        cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        webcam = hardwareMap.get(WebcamName.class, "webcam");
        camera = OpenCvCameraFactory.getInstance().createWebcam(webcam, cameraMonitorViewId);
        pipeline = new cameraDetectionAuto.Center_Stage();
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

    private boolean isCentered(double id) {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
            telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            if ((detection.ftcPose.x > -2 && detection.ftcPose.x < 2) && (detection.ftcPose.yaw < 15 && detection.ftcPose.yaw > -15)) {
                telemetry.addLine(String.format("\n==== Actual centered (ID %d)", detection.id));
                if (detection.id == id) return true;
            }
        }   // end for() loop
        return false;
    }

    private boolean isClose(double id) {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
            telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            if ((detection.ftcPose.y > 2 && detection.ftcPose.y < 5) && (detection.ftcPose.yaw < 15 && detection.ftcPose.yaw > -15)) {
                telemetry.addLine(String.format("\n==== Actual centered (ID %d)", detection.id));
                if (detection.id == id) return true;
            }
        }   // end for() loop
        return false;
    }

    public static class Center_Stage extends OpenCvPipeline {
        Mat mat = new Mat();
        Mat returnMat = new Mat();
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

        public cameraDetectionAuto.Center_Stage.Location location;
        @Override
        public Mat processFrame(Mat input) {
            Scalar lowBlue = new Scalar(0, 0, 95);
            Scalar highBlue = new Scalar(35, 65, 125);
            Scalar lowRed = new Scalar(100, 0, 0);
            Scalar highRed = new Scalar(200, 45, 30);
            Scalar COLOR = new Scalar(100,100,100);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

            Core.inRange(mat, lowRed, highRed, returnMat);
            Mat subMatMiddleRed = mat.submat(middleROI);
            middleRed = (Core.sumElems(subMatMiddleRed).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(mat,lowBlue, highBlue, returnMat);
            Mat subMatMiddleBlue = mat.submat(middleROI);
            middleBlue = (Core.sumElems(subMatMiddleBlue).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(input, lowRed, highRed, returnMat);
            Mat subMatRightRed = returnMat.submat(rightROI);
            rightRed = (Core.sumElems(subMatRightRed).val[0] / rightROI.area() / 255) * 100;

            Core.inRange(input, lowBlue, highBlue, returnMat);
            Mat subMatRightBlue = returnMat.submat(rightROI);
            rightBlue = (Core.sumElems(subMatRightBlue).val[0] / rightROI.area() / 255) * 100;

            Object [][] results = {{cameraDetectionAuto.Center_Stage.Location.Middle, middleRed}, {cameraDetectionAuto.Center_Stage.Location.Middle, middleBlue}, {cameraDetectionAuto.Center_Stage.Location.Right, rightRed}, {cameraDetectionAuto.Center_Stage.Location.Right,rightBlue}};
            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));

            if ((double)results[0][1] < 2){
                location = cameraDetectionAuto.Center_Stage.Location.Left;
            }else{
                location = (cameraDetectionAuto.Center_Stage.Location) results[0][0];
            }

            Imgproc.rectangle(
                    returnMat, // Buffer to draw on
                    new Point(60, 100),
                    new Point(110, 145),
                    COLOR, // The color the rectangle is drawn in
                    2); // Thickness of the rectangle lines

            Imgproc.rectangle(
                    returnMat, // Buffer to draw on
                    new Point(225, 100),
                    new Point(275, 150),
                    COLOR, // The color the rectangle is drawn in
                    2);
            return returnMat;
        }
    }
}