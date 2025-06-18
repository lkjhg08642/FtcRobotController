package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Queue;


@TeleOp(name = "Prototype")
public class protoypeTests extends OpMode {
    private DcMotorEx leftMotor, rightMotor;
    // Servos
    private DcMotorEx intakeExtension;
    double angle = ConstantValues.OUTTAKE_ANGLE_INIT;
    double wristangle = ConstantValues.WRIST_ANGLE_INIT;

    SimpleServo blocker;
    ServoImplEx newBlocker;

    SimpleServo outtakeLift1;
    SimpleServo outtakeLift2;
    SimpleServo rightArm;
    SimpleServo intakeAngle;
    SimpleServo outtakeExtension;
    SimpleServo claw;
    SimpleServo wrist;
    DistanceSensor distance;
    ColorSensor colorSensor;
    ColorRangeSensor colorRangeSensor;


    Queue<Double> distanceMeasurements;
    ElapsedTime distanceTimer = new ElapsedTime();

    AnalogInput ultra;
    int targetAngle = 0;

    @Override
    public void init() {
        // Init'
        leftMotor = hardwareMap.get(DcMotorEx.class, "topSlideMotor");
        rightMotor = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
//        intakeExtension = hardwareMap.get(DcMotorEx.class, "intakeExtensionMotor");
        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
//        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ConstantValues.INTAKE_UP_ANGLE);//8531.456330361523

        outtakeLift1 = new SimpleServo(hardwareMap, "rightArm", 0, 355);
        outtakeLift2 = new SimpleServo(hardwareMap, "leftArm", 0, 355);
        outtakeLift2.setInverted(true);
        outtakeLift1.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
        outtakeLift2.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
        outtakeExtension = new SimpleServo(hardwareMap, "outtakeExtention", 0, 355);
//        outtakeExtension.setInverted(true);
        outtakeExtension.setPosition(ConstantValues.OUTTAKE_EXTENSTION_FULL);

        claw = new SimpleServo(hardwareMap, "claw", 0, 355);
        claw.setInverted(true);
        claw.turnToAngle(ConstantValues.CLAW_OPEN_ANGLE);

//        intakeExtension.setDirection(DcMotor.Direction.REVERSE);
//        intakeExtension.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//
//        intakeExtension.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//        leftMotor.getZeroPowerBehavior();

        //colorSensor = hardwareMap.get(ColorSensor.class, "Color Sensor");
        //colorRangeSensor = hardwareMap.get(ColorRangeSensor.class, "Color Sensor");
        //blocker = new SimpleServo(hardwareMap, "blocker", 0, 355);
//        blocker.setInverted(true);
//        blocker.turnToAngle(0);

//        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);
        wrist.setInverted(true);
        wrist.setPosition(0);
//        outtakeClaw.setDirection(Servo.Direction.REVERSE);
//        intakeExtension.setInverted(true);
//        wrist.setInverted(true);
//        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);
//        intakeExtension.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        //leftArm.setInverted(true);
        //colorSensor.enableLed(false);
    }

    @Override
    public void loop() {
        telemetry.addData("top motor pos:", rightMotor.getCurrentPosition());
        telemetry.addData("bottom motor pos:", leftMotor.getCurrentPosition());
//        telemetry.addData("intake extension motor pos:", intakeExtension.getCurrentPosition());
//        telemetry.addData("hook pos:", leftArm.getPosition());
        telemetry.addData("target pos", targetAngle);

        if (gamepad1.left_bumper)
            targetAngle += 1;
        else if (gamepad1.right_bumper)
            targetAngle -= 1;

        if (gamepad1.a)
            targetAngle = ConstantValues.OUTTAKE_HIGH_BASKET;
        if (gamepad1.b)
            targetAngle = 0;


//        if (gamepad1.x)
//        outtakeExtension.turnToAngle(targetAngle);
//        outtakeLift1.turnToAngle(targetAngle);
        wrist.turnToAngle(targetAngle);
        telemetry.update();
    }

}