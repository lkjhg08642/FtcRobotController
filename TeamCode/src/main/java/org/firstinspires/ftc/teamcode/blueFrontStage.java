package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

import java.util.HashMap;

@Autonomous (name = "blueFrontStage")
public class blueFrontStage extends LinearOpMode {
    String model = "blue_prop.tflite";
    HashMap<int[], String> coords;
    PropDetection detection;

    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.535;
    double slidesUpLow = 510;
    double slidesHighEnough = 1200;
    double slidesDown = 2;
    double intakeClosed = 0.22;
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

        coords = new HashMap<>();

        coords.put(new int[]{385, 155}, "middle");
        coords.put(new int[]{80, 135}, "right");

        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"));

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
                .waitSeconds(0.35)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .lineTo(new Vector2d(-44,-47.5))
                .back(4)
                .strafeLeft(12)
                .forward(34.5)
                .turn(Math.toRadians(90))
                .waitSeconds(5)
                .forward(70)
                //move
                .UNSTABLE_addTemporalMarkerOffset(0.25, () -> moveSlides(slidesHighEnough, 0.825))
                .strafeTo(new Vector2d(-31, 43))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-31,53.5))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.5)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-13.5,49.25))
                .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.35)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .lineTo(new Vector2d(-34,-40.25))
                .back(4)
                .turn(Math.toRadians(90))
                .waitSeconds(8)
                // Moving to deposit
                .forward(60)
                .UNSTABLE_addTemporalMarkerOffset(0.15, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(-40, 43, Math.toRadians(90)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-35.5,53.5))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.5)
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
                .waitSeconds(0.35)
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .waitSeconds(0.35)
                .splineTo(new Vector2d(-41,-32.5), Math.toRadians(60))
                .back(8)
                .lineToLinearHeading(new Pose2d(-62, -36, Math.toRadians(90)))
                .waitSeconds(8)
                .lineTo(new Vector2d(-62, 15))
                //Deposit step
                .UNSTABLE_addTemporalMarkerOffset(0.25, () -> moveSlides(slidesHighEnough, 0.825))
                .lineToLinearHeading(new Pose2d(-44, 43, Math.toRadians(91)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-44,53))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesUpLow, 0.825))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.25)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                .addTemporalMarker(() -> moveSlides(slidesHighEnough, 0.825))
                .waitSeconds(0.5)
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
            String location = detection.locationOfProp();
            if (location != null && location.equals("right")) {
                //camera.stopRecordingPipeline();
                drive.followTrajectorySequence(right);
            }
            else if (location != null && location.equals("middle")) {
                //camera.stopRecordingPipeline();
                drive.followTrajectorySequence(middle);
            }
            else {
                //camera.stopRecordingPipeline();
                drive.followTrajectorySequence(left);
//                id = 3;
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