package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.ConstantValues;

public class Outtake {

    private PIDController pidController;
    private int targetPos;
    private int currentPos;

    private Motor bottomSlideMotor;
    private Motor topSlideMotor;

    SimpleServo leftArm;
    SimpleServo rightArm;

    SimpleServo wrist;
    SimpleServo claw;

    public Outtake(HardwareMap hardwareMap) {
        bottomSlideMotor = new Motor(hardwareMap, "bottomSlideMotor", Motor.GoBILDA.RPM_1150);
        topSlideMotor = new Motor(hardwareMap, "topSlideMotor", Motor.GoBILDA.RPM_1150);

        bottomSlideMotor.setRunMode(Motor.RunMode.PositionControl);
        topSlideMotor.setRunMode(Motor.RunMode.RawPower);
        bottomSlideMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        topSlideMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        pidController = new PIDController(ConstantValues.P, ConstantValues.I, ConstantValues.D);

        targetPos = ConstantValues.BOTTOM_POS;
        currentPos = topSlideMotor.getCurrentPosition();

        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);

        claw = new SimpleServo(hardwareMap, "claw", 0, 355);
        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);

        wrist.setInverted(true);

        rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);

        claw.turnToAngle(ConstantValues.CLAW_OPEN);
        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);
    }

    public class openClaw implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            claw.turnToAngle(ConstantValues.CLAW_OPEN);
            return false;
        }
    }
    public class closeClaw implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            claw.turnToAngle(ConstantValues.CLAW_CLOSED);
            return false;
        }
    }

    public class initArm implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT);
            return false;
        }
    }
    public class highBasketArm implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            rightArm.turnToAngle(ConstantValues.OUTTAKE_HIGH_BASKET);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_HIGH_BASKET);
            return false;
        }
    }
    public class specimenArm implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            rightArm.turnToAngle(ConstantValues.OUTTAKE_FIRST_SPECIMIN);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_FIRST_SPECIMIN);
            return false;
        }
    }
    //TODO: IMPLEMENT GRAB SPECIMIN FROM WALL
//    public class wallArm implements Action {
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//            rightArm.turnToAngle(ConstantValues.OUTTAKE_FIRST_SPECIMIN);
//            leftArm.turnToAngle(ConstantValues.OUTTAKE_FIRST_SPECIMIN);
//            return true;
//        }
//    }


    public class initWrist implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);
            return false;
        }
    }
    public class depositWrist implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
            return false;
        }
    }

    public class updateSlides implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            currentPos = topSlideMotor.getCurrentPosition();
            double powerOutput = pidController.calculate(currentPos, targetPos);
            powerOutput = Math.max(-1, Math.min(1, powerOutput));
            topSlideMotor.set(powerOutput);
            bottomSlideMotor.set(powerOutput);

            telemetryPacket.put("Slide Height", currentPos);
            return true;
        }
    }
    public class slidesSetBottom implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.BOTTOM_POS;
            return false;
        }
    }
    public class slidesSetTop implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.HIGH_BASKET_POS;
            return false;
        }
    }
    public class slidesSetSpecimen implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.FIRST_SPECIMIN_POS;
            return false;
        }
    }

    public Action openClaw() {return new openClaw();}
    public Action closeClaw() {return new closeClaw();}
    public Action initWrist() {return new initWrist();}
    public Action depositWrist() {return new depositWrist();}
    public Action updateSlides() {return new updateSlides();}
    public Action slidesSetBottom() {return new slidesSetBottom();}
    public Action slidesSetTop() {return new slidesSetTop();}
    public Action slidesSetSpecimen() {return new slidesSetSpecimen();}


}
