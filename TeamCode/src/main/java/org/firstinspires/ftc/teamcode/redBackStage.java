package org.firstinspires.ftc.teamcode;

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
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;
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
import java.util.List;

@Autonomous (name = "redBackStage")
public class redBackStage extends LinearOpMode {
    private VisionPortal visionPortal;
    Center_Stage pipeline;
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
    Servo arm;
    Servo rightArm;
    Servo iio;
    Servo flapper;
    Servo intakeControl;
    Servo magnetLifter;

    double armsDown = 0.01;
    double armsUp = 0.4;
    double slidesUpLow = 240;
    double slidesUpMedium = 480;
    double slidesDown = 0;
    double armsMoving = 0;
    double intakeClosed = 0.51;
    double intakeDeposit = 0;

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

        arm = hardwareMap.servo.get("arm");
        rightArm = hardwareMap.servo.get("rightArm");
        flapper = hardwareMap.servo.get("flapper");
        iio = hardwareMap.servo.get("iio");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");

        intakeControl.setPosition(intakeClosed);
        iio.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        rightArm.setPosition(armsDown);

        Pose2d startingPosition = new Pose2d(-64.5,17, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
            .splineTo(new Vector2d(40,10), Math.toRadians(300))
            .waitSeconds(1)
            //Deposit step
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .lineToLinearHeading(new Pose2d(32, 43, Math.toRadians(90)))
            .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
            .forward(2)
            .waitSeconds(0.75)
            .addTemporalMarker(() -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(32,49.5))
            //deposit
            .waitSeconds(0.25)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
            .waitSeconds(0.15)
            .back(2.5)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.25)
            //park
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .waitSeconds(1)
            .back(4)
            .addTemporalMarker(() -> moveSlides(slidesDown, 0.5))
            .strafeTo(new Vector2d(63, 51.5))
            .addTemporalMarker(() -> arm.setPosition(armsDown))
            .forward(4)
            .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .lineTo(new Vector2d(36,19))
                .back(4)
                //Moving to deposit
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineToLinearHeading(new Pose2d(40, 43, Math.toRadians(90)))
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(40,49.5))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(1)
                .back(4)
                .addTemporalMarker(() -> moveSlides(slidesDown, 0.5))
                .strafeTo(new Vector2d(63, 51.5))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
                .lineTo(new Vector2d(44,24))
                .back(7.5)
                //Deposit step
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineToLinearHeading(new Pose2d(46, 43, Math.toRadians(91)))
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(46,49.5))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(1)
                .back(4)
                .addTemporalMarker(() -> moveSlides(slidesDown, 0.5))
                .strafeTo(new Vector2d(63, 51.5))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();

        waitForStart();
        if (opModeIsActive()) {
            telemetry.addData("right", pipeline.rightRed);
            telemetry.addData("middle", pipeline.middleRed);
            if (pipeline.location == pipeline.location.Right) {
                drive.followTrajectorySequence(left);
                telemetry.addData("went right", pipeline.rightRed);
                id = 4;
            }
            else if (pipeline.location == pipeline.location.Middle) {
                drive.followTrajectorySequence(middle);
                telemetry.addData("went middle", pipeline.middleRed);
                id = 5;
            }
            else {
                drive.followTrajectorySequence(right);
                telemetry.addData("went left", "");
                id = 6;
            }
            telemetry.update();
            /*
            initAprilTag();
            TrajectorySequence toBackBoard = drive.trajectorySequenceBuilder(new Pose2d(locator.getPoseEstimate().getX(), locator.getPoseEstimate().getY(), locator.getHeading()))
                    .strafeTo(new Vector2d(locator.getPoseEstimate().getX() + isCentered(id),))
                    .build();
            move_or_stop(0);
            TrajectorySequence deposit = drive.trajectorySequenceBuilder(new Pose2d(locator.getPoseEstimate().getX(), locator.getPoseEstimate().getY(), locator.getHeading()))
                    .addTemporalMarker(() -> moveSlides(slidesUpMedium,0.7))
                    .waitSeconds(1)
                    .addTemporalMarker(() -> rightArm.setPosition(0.4))
                    .waitSeconds(1)
                    .addTemporalMarker(() -> iio.setPosition(0))
                    .waitSeconds(1)
                    .lineTo(new Vector2d(59.25, 51.5))
                    .UNSTABLE_addTemporalMarkerOffset(0.5, () -> rightArm.setPosition(0))
                    .forward(2)
                    .UNSTABLE_addTemporalMarkerOffset(0,() -> moveSlides(slidesDown, 0.7))
                    .turn(180)
                    .build();
            //drive.followTrajectorySequence(deposit);
//            isCentered(2);
//            sleep(5000);
            //sleep(1000);
            //telemetry.addData("pos", Center_Stage.location);
            telemetry.update();
            sleep(2000);
*/
        }
    }

    private void move_or_stop(double power) {
        bottomLeft.setPower(power * 1.25);
        topLeft.setPower(-power * 1.25);
        bottomRight.setPower(-power * 1.25);
        topRight.setPower(power);
    }
    private void forward(double power) {
        bottomLeft.setPower(power);
        topLeft.setPower(power);
        bottomRight.setPower(power);
        topRight.setPower(power);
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

    private double isCentered(double id) {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
            telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            if (detection.id == id) return detection.ftcPose.x;
//            if ((detection.ftcPose.x > -2 && detection.ftcPose.x < 2) && (detection.ftcPose.yaw < 15 && detection.ftcPose.yaw > -15)) {
//                telemetry.addLine(String.format("\n==== Actual centered (ID %d)", detection.id));
//                if (detection.id == id) return true;
//            }
        }   // end for() loop
        return 0;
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
            if ((detection.ftcPose.z > 0.5 && detection.ftcPose.z < 2) && (detection.ftcPose.yaw < 15 && detection.ftcPose.yaw > -15)) {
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
        double rightRed;

        public enum Location {
            Left,
            Middle,
            Right
        }

        // top left and bottom right corners
        static final Rect middleROI = new Rect(
                new Point(78, 115),
                new Point(113, 155));

        static final Rect rightROI = new Rect(
                new Point(245, 125),
                new Point(280, 165));

        public Location location;
        @Override
        public Mat processFrame(Mat orgInput) {
            Mat input = new Mat();
            Core.flip(orgInput, input, 0);
            Scalar lowRed = new Scalar(100, 0, 0);
            Scalar highRed = new Scalar(200, 45, 30);
            Scalar COLOR = new Scalar(100,100,100);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

            Core.inRange(mat, lowRed, highRed, returnMat);
            Mat subMatMiddleRed = mat.submat(middleROI);
            middleRed = (Core.sumElems(subMatMiddleRed).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(mat, lowRed, highRed, returnMat);
            Mat subMatRightRed = returnMat.submat(rightROI);
            rightRed = (Core.sumElems(subMatRightRed).val[0] / rightROI.area() / 255) * 100;

            if (middleRed>rightRed && middleRed>0){
                location = Location.Middle;
            }else if (middleRed<rightRed && rightRed>0){
                location = Location.Right;
            }else{
                location = Location.Left;
            }

            Imgproc.rectangle(
                    returnMat, // Buffer to draw on
                    rightROI,
                    COLOR, // The color the rectangle is drawn in
                    2); // Thickness of the rectangle lines

            Imgproc.rectangle(
                    returnMat, // Buffer to draw on
                    middleROI,
                    COLOR, // The color the rectangle is drawn in
                    2);
            return returnMat;
        }
    }
}