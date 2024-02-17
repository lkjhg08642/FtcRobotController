package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;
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

@Autonomous (name = "redBackStage")
public class redBackStage extends LinearOpMode {
    Center_Stage pipeline;
    OpenCvWebcam camera;
    WebcamName webcam;
    int cameraMonitorViewId;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx upperSlide;
    DcMotorEx lowerSlide;

    DcMotor[] allMotors;
    Servo arm;
    Servo intakeControl;
    Servo magnetLifter;

    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.35;
    double slidesUpLow = 1520;
    double slidesDown = 0;
    double intakeClosed = 0.53;
    double intakeDeposit = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        initPipeline();

        PigeonConfig drive = new PigeonConfig(hardwareMap);
        TwoWheelTrackingLocalizer locator = new TwoWheelTrackingLocalizer(hardwareMap, drive);

        topLeft = hardwareMap.get(DcMotorEx.class,"topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class,"bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class,"topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class,"bottomRight");

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

         allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, upperSlide, lowerSlide};

        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        arm = hardwareMap.servo.get("arm");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");

        intakeControl.setPosition(intakeDeposit);
        magnetLifter.setPosition(0);

        //Init Servo Position
        Pose2d startingPosition = new Pose2d(61.5,17, Math.toRadians(180));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
            .forward(2.75)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.75)
            .splineTo(new Vector2d(40,7), Math.toRadians(230))
            .back(3)
            //Deposit step
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
            .lineToLinearHeading(new Pose2d(30, 43, Math.toRadians(90)))
            .forward(2)
            .waitSeconds(0.75)
            .addTemporalMarker(() -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(30,53))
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
            .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
            .strafeTo(new Vector2d(63, 52))
            .addTemporalMarker(() -> arm.setPosition(armsDown))
            .forward(10)
            .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.75)
                .lineTo(new Vector2d(33,18))
                .back(4)
                //Moving to deposit
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .UNSTABLE_addTemporalMarkerOffset(0.65, () -> moveSlides(slidesUpLow, 0.825))
                .lineToLinearHeading(new Pose2d(36, 43, Math.toRadians(90)))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(36,53))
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
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(63, 51.5))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(10)
                .build();

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.75)
                .lineTo(new Vector2d(41,24))
                .back(7.5)
                //Deposit step
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesUpLow, 0.825))
                .lineToLinearHeading(new Pose2d(40.25, 43, Math.toRadians(90)))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(40.25,53))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(10)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(1)
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(63, 51.5))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(10)
                .build();

        waitForStart();
        if (opModeIsActive()) {
            telemetry.addData("right", pipeline.rightRed);
            telemetry.addData("middle", pipeline.middleRed);
            if (pipeline.location == pipeline.location.Right) {
                drive.followTrajectorySequence(right);
                telemetry.addData("went right", pipeline.rightRed);
            }
            else if (pipeline.location == pipeline.location.Middle) {
                drive.followTrajectorySequence(middle);
                telemetry.addData("went middle", pipeline.middleRed);
            }
            else {
                drive.followTrajectorySequence(left);
                telemetry.addData("went left", "");
            }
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
        double rightRed;

        public enum Location {
            Left,
            Middle,
            Right
        }

        // top left and bottom right corners
        static final Rect rightROI = new Rect(
                new Point(37, 155),
                new Point(72, 195));

        static final Rect middleROI = new Rect(
                new Point(173, 148),
                new Point(208, 188));

        public Location location;
        @Override
        public Mat processFrame(Mat orgInput) {
            Mat input = new Mat();
            Core.flip(orgInput, input, 0);
            Scalar lowRed = new Scalar(90,0,0);
            Scalar highRed = new Scalar(255,92,98);
            Scalar COLOR = new Scalar(100,100,100);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

            Core.inRange(mat, lowRed, highRed, returnMat);
            Mat subMatMiddleRed = returnMat.submat(middleROI);
            middleRed = (Core.sumElems(subMatMiddleRed).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(mat, lowRed, highRed, returnMat);
            Mat subMatRightRed = returnMat.submat(rightROI);
            rightRed = (Core.sumElems(subMatRightRed).val[0] / rightROI.area() / 255) * 100;

            if (middleRed>rightRed && middleRed>25){
                location = Location.Middle;
            }else if (middleRed<rightRed && rightRed>25){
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