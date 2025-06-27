package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import java.util.Queue;

//TODO: 1.Finish Implementing the different states (remember to time wrist and arm togeether) 2.Add manual controls that are only active in a certain state
@TeleOp(name = "teleop")
public class teleop extends OpMode {

    List<Action> runningActions = new ArrayList<>();
    FtcDashboard dash = FtcDashboard.getInstance();

    ColorRangeSensor colorRangeSensor;
    VoltageSensor batteryVoltage;
    DistanceSensor distance;
    WebcamName webcam;
    CameraNav camera;

    MecanumDrive drive;

    Outtake outtake;

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo rightArm;
    SimpleServo leftArm;
    SimpleServo wrist;
    SimpleServo outtakeExtension;
    DcMotor topLeftMotor;
    DcMotor bottomLeftMotor;
    DcMotor topRightMotor;
    DcMotor bottomRightMotor;
    DcMotorEx intakeMotor;
    DcMotorEx bottomSlide;

    DcMotorEx topSlide;
    DcMotorEx intakeExtension;

    double averageDistance;
    double mult = 1;
    double xDistanceToSpecimen;
    Queue<Double> distanceMeasurements;

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime loopTime = new ElapsedTime();

    ElapsedTime distanceTimer = new ElapsedTime();

    PIDController slidePID = new PIDController(ConstantValues.OUTTAKE_P, ConstantValues.OUTTAKE_I, ConstantValues.OUTTAKE_D);

    int outtakeTargetPos = 0;
    int intakeTargetPos = 0;
    double outtakeCurrentPos;
    double intakeCurrentPos;
    double powerOutput;
    double currentBatteryVoltage;
    boolean isHigh = false;
    boolean gotLastSample = false;

    enum SampleColor {
        RED, BLUE, YELLOW, NONE
    }
    SampleColor sampleColor = SampleColor.NONE;
    SampleColor chosenColor = sampleColor.NONE;

    public enum RobotState {
        DRIVING,
        ARMS_DOWN_CLAW_OPEN,
        ARMS_DOWN_CLAW_CLOSED,
        ARMS_OUT_CLAW_CLOSED,
        DEPOSIT,
        OUTTAKE_DOWN,
        SLIDES_DOWN
    }

    RobotState currState = RobotState.DRIVING;

    int currentAngle = ConstantValues.WRIST_ANGLE_INIT;

    Intake intake;

    @Override
    public void init() {
//        intake = new Intake(hardwareMap);
//        outtake = new Outtake(hardwareMap);

        float[] robotPos = getRobotPos();//{0, 0, (float) Math.toRadians(90)};
        drive = new MecanumDrive(hardwareMap, new Pose2d(robotPos[0], robotPos[1], robotPos[2]));
//        outtake = new Outtake(hardwareMap);
        webcam = hardwareMap.get(WebcamName.class, "Webcam 2");
        camera = new CameraNav(webcam, true);

        topLeftMotor = hardwareMap.dcMotor.get("frontLeft");
        bottomLeftMotor = hardwareMap.dcMotor.get("bottomLeft");
        topRightMotor = hardwareMap.dcMotor.get("frontRight");
        bottomRightMotor = hardwareMap.dcMotor.get("bottomRight");

        topLeftMotor.setDirection(DcMotorEx.Direction.REVERSE);
        bottomLeftMotor.setDirection(DcMotorEx.Direction.REVERSE);

        DcMotor[] motors = {topLeftMotor, bottomLeftMotor, topRightMotor, bottomRightMotor};
        for (DcMotor motor : motors)
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        //colorSensor = hardwareMap.get(ColorSensor.class, "Color Sensor");
        colorRangeSensor = hardwareMap.get(ColorRangeSensor.class, "ColorSensor");
        colorRangeSensor.enableLed(true);
        distance = hardwareMap.get(DistanceSensor.class, "distance");
        distanceMeasurements = new LinkedList<>();

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        topSlide = hardwareMap.get(DcMotorEx.class, "topSlideMotor");
        intakeExtension = hardwareMap.get(DcMotorEx.class, "intakeExtensionMotor");

        intakeExtension.setDirection(DcMotorSimple.Direction.REVERSE);
        bottomSlide.setDirection(DcMotorSimple.Direction.REVERSE);

        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeExtension.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        bottomSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER/*DcMotor.RunMode.RUN_USING_ENCODER*/);
        topSlide.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER/*DcMotor.RunMode.RUN_USING_ENCODER*/);
        intakeExtension.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        bottomSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        topSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeExtension.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtakeCurrentPos = topSlide.getCurrentPosition();
        intakeCurrentPos = intakeExtension.getCurrentPosition();

        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        claw = new SimpleServo(hardwareMap, "claw", 0, 100);
        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);
        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);
        outtakeExtension = new SimpleServo(hardwareMap, "outtakeExtention", 0, 355);

        outtakeExtension.setInverted(true);
        outtakeExtension.turnToAngle(ConstantValues.OUTTAKE_EXTENSTION_INIT);

        intakeAngle.turnToAngle(ConstantValues.INTAKE_UP_ANGLE);

        claw.setInverted(true);
        claw.turnToAngle(ConstantValues.CLAW_OPEN_ANGLE);

        leftArm.setInverted(true);
        rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);

//        wrist.setInverted(true);
        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);

        currentBatteryVoltage = batteryVoltage.getVoltage();

        timer.reset();
    }

    @Override
    public void loop() {
        loopTime.reset();
        drive.updatePoseEstimate();
//        outtake.targetPos = outtakeTargetPos;
//        getSpecimenLocations();
//        telemetry.addData("Slide Power:", powerOutput);
        telemetry.addData("Current State:", currState);
        telemetry.addData("x", drive.localizer.getPose().position.x);
        telemetry.addData("y", drive.localizer.getPose().position.y);
        telemetry.addData("heading (deg)", Math.toDegrees(drive.localizer.getPose().heading.toDouble()));
//        telemetry.addData("rr outtake slide values", outtake.currentPos);
//        telemetry.addData("(r, g, b)", "("+colorRangeSensor.red() + ", " + colorRangeSensor.green() + ", "+colorRangeSensor.blue() + ")");
//        telemetry.addData("Loop Time:", loopTime.milliseconds());
        telemetry.addData("Right servoAngle:", rightArm.getAngle());
        telemetry.addData("Left servoAngle:", leftArm.getAngle());
//        telemetry.addData("Color sensor dist:", colorRangeSensor.getDistance(DistanceUnit.CM));
//        telemetry.addData("Sample Distance (CM):", colorRangeSensor.getDistance(DistanceUnit.CM));
//        telemetry.addData("Sample Distance (MM):", colorRangeSensor.getDistance(DistanceUnit.MM));

        //drivetrain stuff here
        if (gamepad1.left_bumper){
            mult = ConstantValues.SLOWMODE;
        }else {
            mult = 1;
        }
        topLeftMotor.setPower((gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x)*mult);
        bottomLeftMotor.setPower((gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x)*mult);
        topRightMotor.setPower((gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x)*mult);
        bottomRightMotor.setPower((gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x)*mult);

        if (currState == RobotState.DRIVING && gamepad2.share) {
            if (gamepad1.left_bumper)
                outtakeTargetPos = ConstantValues.UP_HANG_POS;
            else if (gamepad1.right_bumper) {
//                ConstantValues.P = 0;
                outtakeTargetPos = ConstantValues.LOW_HANG_POS;
            }
            else if (gamepad1.dpad_up)
                outtakeTargetPos = ConstantValues.HIGH_BASKET_POS;
            else if (gamepad1.dpad_down) {
                outtakeTargetPos = ConstantValues.BOTTOM_POS;
//                leftHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//                rightHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
            }

//            if (gamepad1.start) {
//                leftHook.turnToAngle(ConstantValues.LEFT_HOOK_UP_POS);
//                rightHook.turnToAngle(ConstantValues.RIGHT_HOOK_UP_POS);
//            }
//            else if (gamepad1.back) {
//                leftHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//                rightHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//            }
        }


        if (gamepad1.a) {
            double disFrom90 = Math.abs(drive.localizer.getPose().heading.toDouble() - 90);
            double disFromNeg90 = Math.abs(drive.localizer.getPose().heading.toDouble() + 90);
            int angle = 90;
            if (disFrom90 > disFromNeg90)
                angle = -90;
            Actions.runBlocking(new SequentialAction(drive.actionBuilder(drive.localizer.getPose()).turnTo(Math.toRadians(angle)).build()));
        }

//        if (gamepad1.y) {
//
//            double[] specimenGrabPos = {-34, 59.25};
//            double robotWidth = 8.125;
//            double[] depositPosThree = {0, 40};
//
//            Action thingy = drive.actionBuilder(drive.localizer.getPose())
////                    .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.wallArm(), outtake.specimenWristIntake(), outtake.specimenClaw()))
////                    .strafeToSplineHeading(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 8), Math.toRadians(270))
////                    .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] + 4))
//                    .afterTime(0, outtake.closeClaw())
//                    .afterTime(0.25, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm(), outtake.specimenWristDeposit(), outtake.startSlides()))
//                    .waitSeconds(0.25)
//                    .setTangent(Math.toRadians(0))
//                    .strafeToLinearHeading(new Vector2d(depositPosThree[0], depositPosThree[1] + 12), Math.toRadians(90), new TranslationalVelConstraint(100), new ProfileAccelConstraint(-50, 75))
//                    .afterTime(0, outtake.stopSlides())
////                    .afterTime(0, outtake.stopSlides())
////                    .afterDisp(14, outtake.openClaw())
////                    .lineToY(depositPosThree[1])
////                    .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist()))
//                    .build();
//
//            Actions.runBlocking(new ParallelAction(thingy, outtake.updateSlides()));
//            outtakeTargetPos = ConstantValues.SECOND_SPECIMIN_POS;
//
//        } else if (gamepad1.x) {
//            double[] specimenGrabPos = {-40, 60.25};
//            double[] depositPosThree = {0, 50};
//            Action thingyBack = drive.actionBuilder(drive.localizer.getPose())
//                    .afterTime(0, new ParallelAction(outtake.wallArm(), outtake.openClaw(), outtake.startSlides()))
//                    .strafeTo(new Vector2d(depositPosThree[0], depositPosThree[1]))
//                    .waitSeconds(0.1)
//                    .afterTime(0.15, new ParallelAction(outtake.slidesSetBottom(), outtake.specimenWristIntake(), outtake.specimenClaw()))
//                    .strafeToSplineHeading(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 12),  Math.toRadians(270))
//                    .afterTime(0, outtake.stopSlides())
//                    .build();
//            Actions.runBlocking(new ParallelAction(thingyBack, outtake.updateSlides()));
//            outtakeTargetPos = ConstantValues.BOTTOM_POS;
//        }

        //Intake Stuff
        moveOuttake();
        moveIntake();
        if (!gamepad2.square) {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_UP_ANGLE);
        } else {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_DOWN_ANGLE);
        }
        if (gamepad2.left_trigger > 0)
            intakeTargetPos = ConstantValues.INTAKE_EXTENDED_POS + 200;
        else if (gamepad2.right_trigger > 0)
            intakeTargetPos = ConstantValues.INTAKE_EXTENDED_HALF_POS;
        else
            intakeTargetPos = ConstantValues.INTAKE_INIT_POS;

        checkForSample(); // updates sampleColor
        if (gamepad1.dpad_left) { // red (this is super arbitrary)
            chosenColor = SampleColor.RED;
        } else if (gamepad1.dpad_up) { // yellow
            chosenColor = SampleColor.YELLOW;
        } else if (gamepad1.dpad_right) { // blue
            chosenColor = SampleColor.BLUE;
        } else if (gamepad1.dpad_down) { // none
            chosenColor = SampleColor.NONE;
        }

        if (chosenColor != sampleColor && sampleColor != SampleColor.NONE && sampleColor != SampleColor.YELLOW) {
            gamepad2.rumble(100);
        }

        intakeMotor.setPower(gamepad2.right_stick_y + gamepad2.left_stick_y);

//        if (gamepad2.dpad_up)
//            currentAngle += 1;
//        else if (gamepad2.dpad_down)
//            currentAngle -= 1;

//        wrist.turnToAngle(currentAngle);
//        if (gamepad2.circle) outtakeLift.turnToAngle(ConstantValues.OUTTAKE_HIGH_BASKET);

        switch (currState) {
            case DRIVING:
                //default driving states
                if (gamepad2.left_bumper || gamepad2.right_bumper) {
                    isHigh = gamepad2.left_bumper;
                    currState = RobotState.ARMS_DOWN_CLAW_OPEN;
                }
                break;
//
            case ARMS_DOWN_CLAW_OPEN:
                claw.turnToAngle(ConstantValues.CLAW_CLOSED_ANGLE);
                timer.reset();
                currState = RobotState.ARMS_DOWN_CLAW_CLOSED;
                break;
//
            case ARMS_DOWN_CLAW_CLOSED:
                //TODO: ADD slides and arm logic
                if (timer.seconds() > 0.3) {
                    if (isHigh) {
                        turnArm(ConstantValues.OUTTAKE_HIGH_BASKET-10);
                        outtakeTargetPos = ConstantValues.HIGH_BASKET_POS;
                    }
                    else {
                        turnArm(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
                        claw.turnToAngle(ConstantValues.CLAW_SPECIMEN_ANGLE);
                        outtakeTargetPos = ConstantValues.BOTTOM_POS;
                    }
                    timer.reset();
                    currState = RobotState.ARMS_OUT_CLAW_CLOSED;
                }
                break;

//
            case ARMS_OUT_CLAW_CLOSED:
                if (timer.seconds() > 0.3) { //(outtakeCurrentPos >= ConstantValues.ARM_SLIDE_HEIGHT_THRESHOLD)
                    outtakeExtension.turnToAngle(ConstantValues.OUTTAKE_EXTENSTION_FULL);
                    if (isHigh)
                        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_DEPOSIT);
                    else
                        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
                    currState = RobotState.DEPOSIT;
                }
                break;
//
            case DEPOSIT:
                if (gamepad2.dpad_down) {
                    timer.reset();
                    turnArm(ConstantValues.OUTTAKE_ANGLE_INIT);
                    currState = RobotState.OUTTAKE_DOWN;
                }

                if (gamepad2.circle) {
                    claw.turnToAngle(ConstantValues.CLAW_OPEN_ANGLE);
                } else if (gamepad2.cross) {
                    claw.turnToAngle(ConstantValues.CLAW_CLOSED_ANGLE);
                }
//
                if (gamepad2.right_bumper) {
                    outtakeTargetPos = ConstantValues.BOTTOM_POS;
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
                    turnArm(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
                    claw.turnToAngle(ConstantValues.CLAW_SPECIMEN_ANGLE);
                } else if (gamepad2.options) {
                    turnArm(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT - 25);
                    outtakeTargetPos = ConstantValues.SECOND_SPECIMIN_POS;
                } else if (gamepad2.triangle){
//                    claw.turnToAngle(ConstantValues.CLAW_OPEN_ANGLE);
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT); // for angled, put to 250
                    turnArm(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT);
                    outtakeTargetPos = ConstantValues.SECOND_SPECIMIN_POS - 500;
                } else if (gamepad2.left_bumper) {
                    outtakeTargetPos = ConstantValues.HIGH_BASKET_POS;
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_DEPOSIT-10);
                    turnArm(ConstantValues.OUTTAKE_HIGH_BASKET);
                }
                break;
//
            case OUTTAKE_DOWN:
                if (timer.seconds() > 0.3) {
                    wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);
                    outtakeExtension.turnToAngle(ConstantValues.OUTTAKE_EXTENSTION_INIT);
                    outtakeTargetPos = ConstantValues.BOTTOM_POS;
                    claw.turnToAngle(ConstantValues.CLAW_OPEN_ANGLE);
                    currState = RobotState.DRIVING;
                }
                break;
//        }

//        checkForSample();

//        telemetry.update();
        }

//    public void hang() { //USE Roadrunner instead
//        // based on what I can tell of the constant values
//        leftHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//        rightHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//
//        outtakeTargetPos = ConstantValues.UP_HANG_POS;
//        whileMoveSlides();
//        outtakeTargetPos = ConstantValues.LOW_HANG_POS;
//        whileMoveSlides();
//
//        leftHook.turnToAngle(ConstantValues.LEFT_HOOK_UP_POS);
//        rightHook.turnToAngle(ConstantValues.RIGHT_HOOK_UP_POS);
//
//        outtakeTargetPos = ConstantValues.UP_HANG_POS;
//        whileMoveSlides();
//        outtakeTargetPos = ConstantValues.LOW_HANG_POS;
//
    }

    public void turnArm(int angle) {
        leftArm.turnToAngle(angle);
        rightArm.turnToAngle(angle);
    }

    public void moveOuttake() {
        outtakeCurrentPos = (topSlide.getCurrentPosition() + bottomSlide.getCurrentPosition()) / 2.0;
        if (Math.abs(outtakeCurrentPos - outtakeTargetPos) > 5) {
            currentBatteryVoltage = batteryVoltage.getVoltage();
            double voltageScale = 1; //ConstantValues.BASE_BATTERY_POWER / currentBatteryVoltage;
            powerOutput = slidePID.calculate(outtakeCurrentPos, outtakeTargetPos);
            powerOutput = Math.max(-1, Math.min(1, powerOutput));
            topSlide.setPower(powerOutput * voltageScale);
            bottomSlide.setPower(powerOutput * voltageScale);
        }
    }

    public void moveIntake() {
        intakeCurrentPos = intakeExtension.getCurrentPosition();
        if (Math.abs(intakeCurrentPos - intakeTargetPos) > 5) {
            currentBatteryVoltage = batteryVoltage.getVoltage();
            double voltageScale = 1; //ConstantValues.BASE_BATTERY_POWER / currentBatteryVoltage;
            powerOutput = slidePID.calculate(intakeCurrentPos, intakeTargetPos);
            powerOutput = Math.max(-1, Math.min(1, powerOutput));
            intakeExtension.setPower(powerOutput * voltageScale);
        }
    }

    public void checkForSample() {

        if (colorRangeSensor.getDistance(DistanceUnit.CM) < ConstantValues.COLOR_SENSOR_DISTANCE) {
            int[] sampleRGB = {colorRangeSensor.red(), colorRangeSensor.green(), colorRangeSensor.blue()};
            // Color detection of sample
            if (sampleRGB[0] > ConstantValues.COLOR_RED_THRESHOLD_FOR_YELLOW) {
                sampleColor = SampleColor.YELLOW;
                gamepad2.setLedColor(200, 190, 0, -1);
            } else if (sampleRGB[0] > ConstantValues.COLOR_RED_THRESHOLD_FOR_RED) {
                sampleColor = SampleColor.RED;
                gamepad2.setLedColor(150, 0, 0, -1);
            } else {
                sampleColor = SampleColor.BLUE;
                gamepad2.setLedColor(0, 0, 150, -1);
            }
        } else {
            sampleColor = SampleColor.NONE;
            gamepad2.setLedColor(255, 255, 255, -1);
        }
    }

    public float[] getRobotPos() {
        float[] robotPos = new float[3];

        try {
            SharedPreferences prefs = hardwareMap.appContext.getSharedPreferences("Robot_Pos", 0);
            robotPos[0] = prefs.getFloat("x", 0);
            robotPos[1] = prefs.getFloat("y", 1);
            robotPos[2] = prefs.getFloat("heading", 2);

        } catch (Exception e) {
            telemetry.addData("Error", "Falied to get heading");
            telemetry.update();
        }

        return robotPos;
    }

    public void getSpecimenLocations() {
//        double currentDistance = distance.getDistance(DistanceUnit.INCH);
//
//        // Add the current measurement to the queue
//        if (distanceTimer.milliseconds() > 50) {
//            distanceMeasurements.add(currentDistance);
//            distanceTimer.reset();
//        }
//
//        // Remove the oldest measurement if the queue exceeds the limit
//        if (distanceMeasurements.size() > 5) {
//            distanceMeasurements.poll();
//        }

        // Calculate the average distance
        averageDistance = calculateAverage(distanceMeasurements);

        // Get real-world sample locations from the camera
        List<double[]> detectedSamples = camera.getRealWorldSampleLocations(
                averageDistance,
                Math.toRadians(90) - Math.abs(drive.localizer.getPose().heading.toDouble())
        );

        // Process detected samples
//        for (double[] coords : detectedSamples) {
//            telemetry.addLine(String.format("Sample at (%f, %f, %f)", coords[0], coords[1], coords[2]));
//        }
        List<double[]> filtedSamples = new ArrayList<>();
        for (double[] coord : detectedSamples) {
            if (coord[1] < 0) {
                filtedSamples.add(coord);
//                telemetry.addLine(String.format("Sample at (%f, %f, %f)", coord[0], coord[1], coord[2]));
            }
        }

        if (!filtedSamples.isEmpty()) {
            double[] closestSample = filtedSamples.get(0);
            xDistanceToSpecimen = closestSample[0]; // Save x-distance
        } else {
            xDistanceToSpecimen = 0; // No specimen detected, reset to 0
        }
    }
    private double calculateAverage(Queue<Double> measurements) {
        double sum = 0;
        for (double measurement : measurements) {
            sum += measurement;
        }
        return measurements.isEmpty() ? 0 : sum / measurements.size();
    }
    private double tr(double degree) {
        return degree * Math.PI/180;
    }
}

