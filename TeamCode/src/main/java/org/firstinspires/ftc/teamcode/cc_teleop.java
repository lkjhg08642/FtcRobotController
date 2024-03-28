package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.arcrobotics.ftclib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.openftc.easyopencv.OpenCvWebcam;

import java.util.List;

@TeleOp(name = "wow teleop")
public class cc_teleop extends OpMode {
    //Setting Lift States
    public enum LiftState {
        LIFT_SLIDES,
        MOVE_ARMS,
        INTAKE_MOVING,
        MOVE_ARMS_BACK,
        LOWER_SLIDES,
        INTAKE_DOWN,

        INTAKING
    }

    LiftState liftState = LiftState.LIFT_SLIDES;

    PropDetection detections;
    String model = "ground_pixel.tflite";

    double kV = 0.0175;
    double kA = 0.0015;
    double kS = 0;
    SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(kS, kV, kA);

    //Declaring Variables
    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.35;
    double slidesUpLow = 1510;
    double slidesDown = 2;
    double slideLocation = 0;
    double intakeOpen = 0.2575;
    double intakeClosed = 0.53;
    double intakeDeposit = 0;
    boolean close = false;
    boolean lifterUp = false;
    boolean armUp = true;
    boolean depositing = false;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();

    //April Tag Stuff
    private VisionPortal visionPortal;
    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera
    private AprilTagProcessor aprilTag;

    //Declaring Servos and Motors
    Servo arm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;
    Servo stopper;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;
    DcMotorEx winch;

    //DistanceSensor colorSensor;

    public void init() {
        slidesTimer.reset();

        initAprilTag();
        detections = new PropDetection(model, hardwareMap.get(WebcamName.class, "webcam 2"), "pixel");

        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class, "topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");

        winch = hardwareMap.get(DcMotorEx.class, "winch");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, upperSlide, lowerSlide, winch};
        for (DcMotor motor : allMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //Configuring Servos
        arm = hardwareMap.servo.get("arm");
        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");
        stopper = hardwareMap.servo.get("stopper");

        //Init Servo Position
        arm.setPosition(armsUp);
        intakeControl.setPosition(intakeDeposit);
        magnetLifter.setPosition(0);
        stopper.setPosition(0.1);

        //colorSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
    }

    public void loop() {

        //Copying previous gamepad inputs
        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        //Automated Outtaking
        switch (liftState) {
            case LIFT_SLIDES:
//                if (gamepad2.square) slideLocation = slidesUpLow;
//                else if (gamepad2.triangle) slideLocation = slidesUpMedium;
                if (gamepad2.dpad_up) {
                    depositing = true;
                    arm.setPosition(armsMoving);
                    intakeControl.setPosition(intakeClosed);
                    moveSlides(slidesUpLow, 1);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS;
                }
                else if (gamepad1.left_bumper) {
                    liftState = LiftState.INTAKING;
                }
                break;

            case MOVE_ARMS:
                if (slidesTimer.seconds() >= 1) {
                    arm.setPosition(armsUp);
                    liftState = LiftState.INTAKE_MOVING;
                }
                break;

            case INTAKE_MOVING:
                moveSlides(slidesUpLow + gamepad2.left_trigger * 210 + gamepad2.right_trigger * 210, 0.6);

                if (gamepad2.dpad_down) {
                    intakeControl.setPosition(intakeClosed);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS_BACK;
                }
                break;

            case MOVE_ARMS_BACK:
                if (slidesTimer.seconds() >= 0.35) {
                    arm.setPosition(armsMoving);
                    armsTimer.reset();
                    liftState = LiftState.LOWER_SLIDES;
                }
                break;

            case LOWER_SLIDES:
                if (armsTimer.seconds() >= 0.5) {
                    moveSlides(slidesDown, 1);
                    slidesTimer.reset();
                    liftState = LiftState.INTAKE_DOWN;
                }
                break;

            case INTAKE_DOWN:
                if (slidesTimer.seconds() >= 1) {
                    //arm.setPosition(armsDown);
                    intakeControl.setPosition(intakeOpen);
                    depositing = false;
                    liftState = LiftState.LIFT_SLIDES;
                }

                break;

            case INTAKING:
                if (detections.xLocation() < 318)
                    while (detections.xLocation() < 320 && detections.xLocation() != 800) {
                        strafeMotors(-10,0.5);
                    }
                else if (detections.xLocation() > 320)
                    while (detections.xLocation() > 320 && detections.xLocation() != 800) {
                        strafeMotors(10, 0.5);
                    }
                strafeMotors(0,0);
                liftState = LiftState.LIFT_SLIDES;
                break;
        }
        // small optimization, instead of repeating ourselves in each
        // lift state case besides LIFT_START for the cancel action,
        // it's just handled here
        //Driver Controls

        if (gamepad1.left_trigger > 0) {
            //Micro Controls
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
        }

        else {
            //Regular Speed
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
        }
    try {
        if (isNotAngled() && !close) {
            gamepad1.rumble(100);
            //gamepad2.rumble(500);
            close = true;
            //pixelIntaked = true;
        } else
            close = false;
    }
    catch (Exception e){
            telemetry.addLine("April Tags had an accident");
        }

        //Intake Outtake
        if (gamepad2.circle) {
            intakeControl.setPosition(intakeClosed);
        }
        //only run when depositing
        if (gamepad2.cross) {
            intakeControl.setPosition(intakeDeposit);
        }
        //Only for driver related errors
        if (gamepad2.square)
            intakeControl.setPosition(intakeOpen);

        intaker.setPower(-gamepad2.left_stick_y);

        //Arm
        if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper)
            armUp = !armUp;

        if (armUp && !depositing)
            arm.setPosition(armsMoving);
        else if (!depositing)
            arm.setPosition(armsDown);

        //Lifter
        if (gamepad2.share) {
            magnetLifter.setPosition(0.33);
            lifterUp = true;
        }

        else if (gamepad2.options)
            magnetLifter.setPosition(0);

        if (lifterUp)
            winch.setPower((gamepad2.right_stick_y));

        if(gamepad1.touchpad)
            stopper.setPosition(0.3);
        else
            stopper.setPosition(0.1);

        if (gamepad1.square) magnetLifter.setPosition(magnetLifter.getPosition() + 0.0025);
        else if (gamepad1.circle) magnetLifter.setPosition(magnetLifter.getPosition() - 0.0025);

        telemetry.addData("magnet servo pos", magnetLifter.getPosition());
        telemetry.addData("lift state", liftState);
        telemetry.addData("slideEncoder value", lowerSlide.getCurrentPosition());
        telemetry.update();
    }

    public void moveSlides(double moveVal, double power) {
        upperSlide.setTargetPosition((int) moveVal);
        lowerSlide.setTargetPosition((int) moveVal);
        upperSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lowerSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        upperSlide.setPower(power);
        lowerSlide.setPower(power);
    }

    public void strafeMotors(double vel, double accel) {
        double power = feedforward.calculate(vel, accel);
        topLeft.setPower(-power);
        bottomLeft.setPower(power);
        topRight.setPower(power);
        bottomRight.setPower(-power);
    }



    public void resetMotorBehavior() {
        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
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

    private boolean isNotAngled() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());
        double total = 0;
         //Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            telemetry.addLine(String.format("\n==== Centered (ID %d)", detection.id));
            telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            total += Math.abs(detection.ftcPose.yaw);
        }   // end for() loop
        if (total / currentDetections.size() <= 15) return true;
        return false;
    }
}