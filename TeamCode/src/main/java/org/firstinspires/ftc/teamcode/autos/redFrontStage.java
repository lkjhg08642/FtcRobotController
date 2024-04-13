package org.firstinspires.ftc.teamcode.autos;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.PropDetection;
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

import java.util.Arrays;
import java.util.HashMap;
import java.util.List;

@Autonomous (name = "redFrontStage")
public class redFrontStage extends LinearOpMode {

    String model = "red_prop.tflite";
    HashMap<int[], String> coords;
    PropDetection detection;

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

    double armsDown = 0.037;
    double armsMoving = 0;
    double armsUp = 0.55;
    double slidesUpLow = 510;
    double slidesUpMiddle = 700;

    double slidesHighEnough = 1200;
    double slidesDown = 2;
    double intakeClosed = 0.22;
    double intakeDeposit = 0;

    int id = 0;
    ElapsedTime timer = new ElapsedTime();

    // road runner/april tag variables
    double posBoardLeft = 31.5; // 34
    double posBoardMid = 38.8;
    double posBoardRight = 45.5;
    double posBoardY = 55;

    @Override
    public void runOpMode() throws InterruptedException {

        coords = new HashMap<>();

        coords.put(new int[]{165, 135}, "middle");
        coords.put(new int[]{545, 120}, "left");

        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"), true);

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

        intakeControl.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        intakeControl.setPosition(intakeDeposit);

        Pose2d startingPosition = new Pose2d(63.2,-40, Math.toRadians(180));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence leftFirst = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25) // 0.75
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.15)
                .lineTo(new Vector2d(43,-48))
                .back(4)
                .strafeRight(12)
                .forward(32)
                .turn(Math.toRadians(-90))
                .forward(50)
                .strafeRight(10)
                .build();

        TrajectorySequence leftSecond = drive.trajectorySequenceBuilder(leftFirst.end())
                //Deposit step
                .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(34, 43, Math.toRadians(90)))
                .forward(2)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(posBoardLeft,posBoardY))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpMiddle, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(3)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(13.5,49.25))
                .forward(4)
                .build();

        TrajectorySequence middleFirst = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.25)
                .lineTo(new Vector2d(34,-40.25))
                .back(3)
                .turn(Math.toRadians(-90))
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .forward(45)
                .build();

        TrajectorySequence middleSecond = drive.trajectorySequenceBuilder(middleFirst.end())
                //Moving to deposit
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(39, 43, Math.toRadians(90)))
                .forward(2)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .waitSeconds(0.25)
                .lineTo(new Vector2d(posBoardMid,posBoardY))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpMiddle, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.25)
                //park
                .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> arm.setPosition(armsMoving))
                .waitSeconds(0.25)
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(13.5,49.25))
                .forward(4)
                .build();

        TrajectorySequence rightFirst = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.35)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .splineTo(new Vector2d(40,-31), Math.toRadians(140))
                .back(10)
                .lineToLinearHeading(new Pose2d(61, -36, Math.toRadians(90)))
                .lineTo(new Vector2d(60, 15))
                .strafeLeft(10)
                .build();

        TrajectorySequence rightSecond = drive.trajectorySequenceBuilder(rightFirst.end())
                //Deposit step
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(40.25, 43, Math.toRadians(90)))
                .forward(2)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(posBoardRight,posBoardY))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpMiddle, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.35)
                //park
                .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(13.5,49.25))
                .forward(4)
                .build();




        waitForStart();
        if (opModeIsActive()) {
            String location = detection.locationOfProp();
            telemetry.addLine(String.format("detected: %s", location));
            telemetry.update();

            // from right to left
            int[] aprilTagIDs = {6, 5, 4};
            TrajectorySequence[] firstSeq = {rightFirst, middleFirst, leftFirst};
            TrajectorySequence[] secondSeq = {rightSecond, middleSecond, leftSecond};

            int index = 0; // default right
            if (location != null && location.equals("left")) {
                index = 2;
            } else if (location != null && location.equals("middle")) {
                index = 1;
            }
            id = aprilTagIDs[index]; // april tag id
            drive.followTrajectorySequence(firstSeq[index]); // follow first sequence
            timer.reset();
            while(!detection.canSeeAprilTag(id) && timer.seconds() <= 6) {
                telemetry.addLine("waiting");
                telemetry.addData("can see april tag?", detection.canSeeAprilTag(id));
                telemetry.update();
            }
            if (detection.canSeeAprilTag(id)) {
                telemetry.addLine("can see april tag");
                telemetry.update();
            }
            drive.followTrajectorySequence(secondSeq[index]);

//            if (location != null && location.equals("left")) {
//                drive.followTrajectorySequence(left);
//            }
//            else if (location != null && location.equals("middle")) {
//                drive.followTrajectorySequence(middle);
//            }
//            else {
//                drive.followTrajectorySequence(right);
//            }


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
}