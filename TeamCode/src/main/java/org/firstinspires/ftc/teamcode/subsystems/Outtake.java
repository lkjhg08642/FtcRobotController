package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.fasterxml.jackson.databind.ser.impl.FailingSerializer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.ConstantValues;

public class Outtake {

    private final PIDController pidController;
    public int targetPos;
    public int currentPos;

    private final DcMotorEx bottomSlideMotor;
    private final DcMotorEx topSlideMotor;

    SimpleServo leftArm;
    SimpleServo rightArm;

    SimpleServo outtakeExtension;

    SimpleServo wrist;
    SimpleServo claw;

    private boolean run = true;

    public Outtake(HardwareMap hardwareMap) {
        bottomSlideMotor = hardwareMap.get(DcMotorEx.class, "bottomSlideMotor");
        topSlideMotor = hardwareMap.get(DcMotorEx.class, "topSlideMotor");

        bottomSlideMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        topSlideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomSlideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        bottomSlideMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        topSlideMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        bottomSlideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        topSlideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pidController = new PIDController(ConstantValues.OUTTAKE_P, ConstantValues.OUTTAKE_I, ConstantValues.OUTTAKE_D);

        targetPos = ConstantValues.BOTTOM_POS;
        currentPos = (topSlideMotor.getCurrentPosition() + bottomSlideMotor.getCurrentPosition()) / 2;

        claw = new SimpleServo(hardwareMap, "claw", 0, 100);
        wrist = new SimpleServo(hardwareMap, "wrist", 0, 355);
        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);
        outtakeExtension = new SimpleServo(hardwareMap, "outtakeExtention", 0, 355);

        outtakeExtension.setInverted(true);
        outtakeExtension.turnToAngle(ConstantValues.OUTTAKE_EXTENSTION_INIT);

        claw.setInverted(true);
        claw.turnToAngle(ConstantValues.CLAW_CLOSED_ANGLE);

//        wrist.setInverted(true);
        wrist.turnToAngle(ConstantValues.WRIST_ANGLE_INIT);

        leftArm.setInverted(true);
        rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT + 70);
        leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT + 70);
    }

    public class openClaw implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            claw.turnToAngle(ConstantValues.CLAW_OPEN_ANGLE);
            return false;
        }
    }
    public class closeClaw implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            claw.turnToAngle(ConstantValues.CLAW_CLOSED_ANGLE);
            return false;
        }
    }
    public class specimenClaw implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            claw.turnToAngle(ConstantValues.CLAW_SPECIMEN_ANGLE);
            return false;
        }
    }

    public class extendOuttake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            outtakeExtension.turnToAngle(ConstantValues.OUTTAKE_EXTENSTION_FULL);
            return false;
        }
    }

    public class retractOuttake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            outtakeExtension.turnToAngle(ConstantValues.OUTTAKE_EXTENSTION_INIT);
            return false;
        }
    }

//    public class raiseHooks implements Action {
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//            leftHook.turnToAngle(ConstantValues.RIGHT_HOOK_UP_POS-12);
//            rightHook.turnToAngle(ConstantValues.RIGHT_HOOK_UP_POS-12);
//            return false;
//        }
//    }
//    public class lowerHooks implements Action {
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//            leftHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//            rightHook.turnToAngle(ConstantValues.HOOK_INIT_POS);
//            return false;
//        }
//    }

    public class initArm implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT - 7);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT - 7);
            return false;
        }
    }

    public class initFirstArm implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            rightArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT + 2);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_ANGLE_INIT + 2);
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
            rightArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT);
            return false;
        }
    }
    public class wallArm implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            rightArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
            return false;
        }
    }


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
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_DEPOSIT);
            return false;
        }
    }
    public class specimenWristIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
            return false;
        }
    }
    public class specimenWristDeposit implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_SPECIMEN);
            return false;
        }
    }

    public class updateSlides implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            currentPos = (topSlideMotor.getCurrentPosition() + bottomSlideMotor.getCurrentPosition()) / 2;
            double powerOutput = pidController.calculate(currentPos, targetPos);
            powerOutput = Math.max(-1, Math.min(1, powerOutput));
            topSlideMotor.setPower(powerOutput);
            bottomSlideMotor.setPower(powerOutput);

            telemetryPacket.put("Slide Height", currentPos);
            FtcDashboard dashboard = FtcDashboard.getInstance();
            dashboard.sendTelemetryPacket(telemetryPacket);
            return run;
        }
    }
    public class slidesSetBottom implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.BOTTOM_POS;
            return false;
        }
    }
    public class slidesSetIdle implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.BOTTOM_POS + 400;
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
            targetPos = ConstantValues.SECOND_SPECIMIN_POS;
            return false;
        }
    }

    public class stopSlides implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            run = false;
            return false;
        }
    }
    public class startSlides implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            run = true;
            return false;
        }
    }
    public class intakeSpec implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.BOTTOM_POS;
            rightArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_INTAKE);
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
            return false;
        }
    }

    public class scoreSpecInital implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.SECOND_SPECIMIN_POS - 500;
            rightArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT);
            wrist.turnToAngle(ConstantValues.WRIST_ANGLE_STRAIGHT);
            return false;
        }
    }

    public class scoreSpecFinal implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.SECOND_SPECIMIN_POS + 200;
            rightArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT - 25);
            leftArm.turnToAngle(ConstantValues.OUTTAKE_SPECIMEN_DEPOSIT - 25);
            return false;
        }
    }

    public Action openClaw() {return new openClaw();}
    public Action closeClaw() {return new closeClaw();}
    public Action specimenClaw() {return new specimenClaw();}
    public Action extendOuttake() {return new extendOuttake();}
    public Action retractOuttake() {return new retractOuttake();}
//    public Action raiseHooks() {return new raiseHooks();}
//    public Action lowerHooks() {return new lowerHooks();}
    public Action initWrist() {return new initWrist();}
    public Action depositWrist() {return new depositWrist();}
    public Action specimenWristIntake() {return new specimenWristIntake();}
    public Action specimenWristDeposit() {return new specimenWristDeposit();}
    public Action updateSlides() {return new updateSlides();}
    public Action slidesSetBottom() {return new slidesSetBottom();}
    public Action slidesSetIdle() {return new slidesSetIdle();}
    public Action slidesSetTop() {return new slidesSetTop();}
    public Action slidesSetSpecimen() {return new slidesSetSpecimen();}
    public Action startSlides() {return new startSlides();}
    public Action stopSlides() {return new stopSlides();}
    public Action highBasketArm() {return new highBasketArm();}
    public Action specimenArm() {return new specimenArm();}
    public Action wallArm() {return new wallArm();}
    public Action initArm() {return new initArm();}
    public Action initFirstArm() {return new initFirstArm();}
    public Action intakeSpec() {return new intakeSpec();}
    public Action scoreSpecInital() {return new scoreSpecInital();}
    public Action scoreSpecFinal() {return new scoreSpecFinal();}

}
