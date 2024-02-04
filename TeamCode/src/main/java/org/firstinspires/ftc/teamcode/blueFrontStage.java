package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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

@Autonomous (name = "blueFrontStage")
public class blueFrontStage extends LinearOpMode {
    Center_Stage pipeline;
    OpenCvWebcam camera;
    WebcamName webcam;
    int cameraMonitorViewId;

    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.35;
    double slidesUpLow = 1650;
    double slidesDown = 0;
    double intakeClosed = 0.53;
    double intakeDeposit = 0;
    boolean pixelDeposited = false;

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
        intakeControl.setPosition(intakeDeposit);

        //Init Servo Position

        Pose2d startingPosition = new Pose2d(-61.75,-40, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.75)
                .lineTo(new Vector2d(-44,-47.5))
                .back(4)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .strafeLeft(12)
                .forward(34.5)
                .turn(Math.toRadians(90))
                .waitSeconds(5)
                .forward(70)
                //move
                .UNSTABLE_addTemporalMarkerOffset(0.25, () -> moveSlides(slidesUpLow, 0.825))
                .strafeTo(new Vector2d(-31, 43))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-31,53.5))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.75)
                .lineTo(new Vector2d(-34,-40.25))
                .back(4)
                .turn(Math.toRadians(90))
                .waitSeconds(8)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .forward(60)
                .UNSTABLE_addTemporalMarkerOffset(0.15, () -> moveSlides(slidesUpLow, 0.825))
                .lineToLinearHeading(new Pose2d(-40, 43, Math.toRadians(90)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-35.5,53.5))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.75)
                .splineTo(new Vector2d(-41,-32.5), Math.toRadians(60))
                .back(8)
                .lineToLinearHeading(new Pose2d(-62, -36, Math.toRadians(90)))
                .waitSeconds(8)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .lineTo(new Vector2d(-62, 15))
                //Deposit step
                .UNSTABLE_addTemporalMarkerOffset(0.25, () -> moveSlides(slidesUpLow, 0.825))
                .lineToLinearHeading(new Pose2d(-44, 43, Math.toRadians(91)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-44,53))
                //deposit
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.35)
                .back(6)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();




        waitForStart();
        if (opModeIsActive()) {
            if (pipeline.location == Center_Stage.Location.Right) {
                //camera.stopRecordingPipeline();
                drive.followTrajectorySequence(right);
            }
            else if (pipeline.location == Center_Stage.Location.Middle) {
                //camera.stopRecordingPipeline();
                drive.followTrajectorySequence(middle);
            }
            else {
                //camera.stopRecordingPipeline();
                drive.followTrajectorySequence(left);
//                id = 3;
            }
            //drive.followTrajectorySequence(deposit);
//            isCentered(2);
//            sleep(5000);
            //sleep(1000);
            telemetry.addData("pos", pipeline.location);
            telemetry.addData("rightPercentage", pipeline.rightBlue);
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
        double rightBlue;

        public enum Location {
            Left,
            Middle,
            Right
        }

        // top left and bottom right corners
        static final Rect rightROI = new Rect(
                new Point(30, 170),
                new Point(70, 210));

        static final Rect middleROI = new Rect(
                new Point(175, 125),
                new Point(210, 165));

        public Location location;
        @Override
        public Mat processFrame(Mat orgInput) {
            Mat input = new Mat();
            Core.flip(orgInput, input, 0);
            Scalar lowBlue = new Scalar(0, 0, 80);
            Scalar highBlue = new Scalar(85, 115, 255);
            Scalar COLOR = new Scalar(100,100,100);

            Imgproc.cvtColor(input, mat, Imgproc.COLOR_RGBA2RGB);

            Core.inRange(mat, lowBlue, highBlue, returnMat);
            Mat subMatMiddleBlue = returnMat.submat(middleROI);
            middleBlue = (Core.sumElems(subMatMiddleBlue).val[0] / middleROI.area() / 255) * 100;

            Core.inRange(mat, lowBlue, highBlue, returnMat);
            Mat subMatRightBlue = returnMat.submat(rightROI);
            rightBlue = (Core.sumElems(subMatRightBlue).val[0] / rightROI.area() / 255) * 100;

//            Object [][] results = {{Location.Middle, middleBlue}, {Location.Left, leftBlue}};
//            Arrays.sort(results, (b, a) -> (int) (Math.round((Double) a[1]) - Math.round((Double) b[1])));
//
//            if ((double)results[0][1] < 2){
//                location = Location.Right;
//            }else{
//                location = (Location) results[0][0];
//            }

            if (middleBlue > rightBlue && middleBlue > 25){
                location = Location.Middle;
            }else if (rightBlue > middleBlue && rightBlue > 25){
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