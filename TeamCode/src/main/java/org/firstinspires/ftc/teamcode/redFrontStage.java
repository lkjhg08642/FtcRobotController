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

    double armsDown = 0.05;
    double armsMoving = 0;
    double armsUp = 0.535;
    double slidesUpLow = 510;
    double slidesHighEnough = 1200;
    double slidesDown = 2;
    double intakeClosed = 0.22;
    double intakeDeposit = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        coords = new HashMap<>();

        coords.put(new int[]{165, 135}, "middle");
        coords.put(new int[]{545, 120}, "left");

        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"));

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

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.35) // 0.75
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .lineTo(new Vector2d(43,-48))
                .back(4)
                .strafeRight(12)
                .forward(32)
                .turn(Math.toRadians(-90))
                .waitSeconds(5)
                .forward(70)
                //Deposit step
                .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(34, 43, Math.toRadians(90)))
                .forward(2)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(34,55))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(3)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.5)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.25)
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(13.5,49.25))
                .forward(4)
                .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.35)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .lineTo(new Vector2d(34,-40.25))
                .back(3)
                .turn(Math.toRadians(-90))
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(6)
                .forward(60)
                //Moving to deposit
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(39, 43, Math.toRadians(90)))
                .forward(2)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .waitSeconds(0.25)
                .lineTo(new Vector2d(39,55))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .waitSeconds(0.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.5)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.25)
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(13.5,49.25))
                .forward(4)
                .build();

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.35)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .splineTo(new Vector2d(40,-31), Math.toRadians(140))
                .back(10)
                .lineToLinearHeading(new Pose2d(61, -36, Math.toRadians(90)))
                .waitSeconds(6)
                .lineTo(new Vector2d(60, 15))
                //Deposit step
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(40.25, 43, Math.toRadians(90)))
                .forward(2)
                .waitSeconds(0.75)
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(43.5,55))
                //deposit
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .waitSeconds(0.055)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.35)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.25)
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(13.5,49.25))
                .forward(4)
                .build();




        waitForStart();
        if (opModeIsActive()) {
            String location = detection.locationOfProp();
            if (location != null && location.equals("left")) {
                drive.followTrajectorySequence(left);
            }
            else if (location != null && location.equals("middle")) {
                drive.followTrajectorySequence(middle);
            }
            else {
                drive.followTrajectorySequence(right);
            }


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