package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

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

@Autonomous (name = "blueBackStage")
public class blueBackStage extends LinearOpMode {
    Center_Stage pipeline;
    OpenCvWebcam camera;
    WebcamName webcam;
    int cameraMonitorViewId;

    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    private AprilTagProcessor aprilTag;

    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.35;
    double slidesUpLow = 620;
    double slidesUpMedium = 670;
    double slidesDown = 0;
    double slideLocation = 0;
    double intakeOpen = 0.31;
    double intakeClosed = 0.51;
    double intakeDeposit = 0;
    boolean pixelDeposited = false;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    //Declaring Servos and Motors
    Servo arm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;

    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;

    DcMotor[] allMotors;

    @Override
    public void runOpMode() throws InterruptedException {
        initPipeline();

        PigeonConfig drive = new PigeonConfig(hardwareMap);
        TwoWheelTrackingLocalizer locator = new TwoWheelTrackingLocalizer(hardwareMap, drive);

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        allMotors = new DcMotor[]{upperSlide, lowerSlide};

        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        arm = hardwareMap.servo.get("arm");
        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");

        //Init Servo Position
        intakeControl.setPosition(intakeClosed);
        magnetLifter.setPosition(0);

        Pose2d startingPosition = new Pose2d(-64.5,17, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
            .splineTo(new Vector2d(-40,10), Math.toRadians(300))
            .waitSeconds(1)
            //Deposit step
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .lineToLinearHeading(new Pose2d(-32, 43, Math.toRadians(90)))
            .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
            .forward(2)
            .waitSeconds(0.75)
            .addTemporalMarker(() -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(-32,49.5))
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
            .strafeTo(new Vector2d(-63, 51.5))
            .addTemporalMarker(() -> arm.setPosition(armsDown))
            .forward(4)
            .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .lineTo(new Vector2d(-36,19))
                .back(4)
                //Moving to deposit
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineToLinearHeading(new Pose2d(-40, 43, Math.toRadians(90)))
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-40,49.5))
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
                .strafeTo(new Vector2d(-63, 51.5))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
                .lineTo(new Vector2d(-44,24))
                .back(7.5)
                //Deposit step
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineToLinearHeading(new Pose2d(-46, 43, Math.toRadians(91)))
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-46,49.5))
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
                .strafeTo(new Vector2d(-63, 51.5))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();



        waitForStart();
        if (opModeIsActive()) {
            telemetry.addData("right","");
            telemetry.addData("left", pipeline.leftBlue);
            telemetry.addData("middle", pipeline.middleBlue);
            if (pipeline.location == Center_Stage.Location.Left) {
                drive.followTrajectorySequence(left);
//                telemetry.addData("left", pipeline.leftBlue);
//                telemetry.addData("middle", pipeline.middleBlue);
            }
            else if (pipeline.location == Center_Stage.Location.Middle) {
                drive.followTrajectorySequence(middle);
//                telemetry.addData("left", pipeline.leftBlue);
//                telemetry.addData("middle", pipeline.middleBlue);
            }
            else {
                drive.followTrajectorySequence(right);
//                telemetry.addData("right","");
//                telemetry.addData("left", pipeline.leftBlue);
//                telemetry.addData("middle", pipeline.middleBlue);
            }
            telemetry.update();

//            isCentered(2);
//            sleep(5000);
            //sleep(1000);
            //telemetry.addData("pos", Center_Stage.location);
            telemetry.update();
            sleep(2000);

        }
    }

    public void moveSlides(double moveVal, double power) {
        upperSlide.setTargetPosition((int) moveVal);
        lowerSlide.setTargetPosition((int) moveVal);
        upperSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lowerSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        upperSlide.setPower(power);
        lowerSlide.setPower(power);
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

    public static class Center_Stage extends OpenCvPipeline {
        Mat mat = new Mat();
        Mat returnMat = new Mat();
        double middleRed;
        double middleBlue;
        double rightRed;
        double leftBlue;

        public enum Location {
            Left,
            Middle,
            Right
        }

        // top left and bottom right corners
        static final Rect middleROI = new Rect(
                new Point(78, 115),
                new Point(113, 155));

        static final Rect leftROI = new Rect(
                new Point(245, 125),
                new Point(280, 165));

        public Location location;
        @Override
        public Mat processFrame(Mat orgInput) {
            Mat input = new Mat();
            Core.flip(orgInput, input, 0);
            Scalar lowBlue = new Scalar(0, 0, 95);
            Scalar highBlue = new Scalar(75, 105, 155);
            Scalar COLOR = new Scalar(100,100,100);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

            Core.inRange(mat, lowBlue, highBlue, returnMat);
            Mat subMatMiddleBlue = returnMat.submat(middleROI);
            middleBlue = (Core.sumElems(subMatMiddleBlue).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(mat, lowBlue, highBlue, returnMat);
            Mat subMatLeftBlue = returnMat.submat(leftROI);
            leftBlue = (Core.sumElems(subMatLeftBlue).val[0] / leftROI.area() / 255) * 100;

//            Object [][] results = {{Location.Middle, middleBlue}, {Location.Left, leftBlue}};
//            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));
//
//            if ((double)results[0][1] < 2){
//                location = Location.Right;
//            }else{
//                location = (Location) results[0][0];
//            }

            if (middleBlue > leftBlue && middleBlue > 0){
                location = Location.Middle;
            }else if (leftBlue > middleBlue && leftBlue > 0){
                location = Location.Left;
            }else{
                location = Location.Right;
            }
            Imgproc.rectangle(
                    returnMat, // Buffer to draw on
                    leftROI,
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