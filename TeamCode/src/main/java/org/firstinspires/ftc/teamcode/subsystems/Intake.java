package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.ConstantValues;

public class Intake {

    private int currentPos, targetPos;
    private boolean runSlides = true;
    private PIDController pidController;

    private SimpleServo intakeAngle;
    private DcMotorEx intakeExtension;
    private Motor intakeMotor;
    private ColorRangeSensor sampleDetector;

    public Intake(HardwareMap hardwareMap) {
        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        intakeMotor = new Motor(hardwareMap, "intakeMotor");
        intakeExtension = hardwareMap.get(DcMotorEx.class, "intakeExtensionMotor");

//        intakeExtension.setDirection(DcMotorSimple.Direction.REVERSE);

        sampleDetector = hardwareMap.get(ColorRangeSensor.class, "ColorSensor");

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);

        intakeMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);

        intakeExtension.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeExtension.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeExtension.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pidController = new PIDController(ConstantValues.OUTTAKE_P, ConstantValues.OUTTAKE_I, ConstantValues.OUTTAKE_D);

        targetPos = ConstantValues.INTAKE_INIT_POS;
        currentPos = intakeExtension.getCurrentPosition();

    }

    public class raiseIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
            return false;
        }
    }

    public class lowerIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_DOWN);
            return false;
        }
    }
    public class outtakeIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_DOWN + 8);
            return false;
        }
    }

    public class extendIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.INTAKE_EXTENDED_POS;
            return false;
        }
    }
    public class extendIntakeHalf implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.INTAKE_EXTENDED_HALF_POS;
            return false;
        }
    }
    public class extendIntakeSecondSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = 960;
            return false;
        }
    }
    public class extendIntakeThirdSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = 1200;
            return false;
        }
    }
    public class retractIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            targetPos = ConstantValues.INTAKE_INIT_POS;
            return false;
        }
    }

    public class intakeSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeMotor.set(-ConstantValues.INTAKE_POWER * 0.8);
            return false;
        }
    }

    public class stopIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeMotor.set(0);
            return false;
        }
    }

    public class outtakeSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeMotor.set(1);
            return false;
        }
    }

    public class updateSlides implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            currentPos = intakeExtension.getCurrentPosition();
            double voltageScale = 1; //ConstantValues.BASE_BATTERY_POWER / currentBatteryVoltage;
            double powerOutput = pidController.calculate(currentPos, targetPos);
            powerOutput = Math.max(-1, Math.min(1, powerOutput));
            intakeExtension.setPower(powerOutput * voltageScale);
            return runSlides;
        }
    }

    public class stopSlides implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            runSlides = false;
            return false;
        }
    }
    public class startSlides implements Action {

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            runSlides = true;
            return false;
        }
    }

    public Action raiseIntake() {return new raiseIntake();}
    public Action lowerIntake() {return new lowerIntake();}
    public Action outtakeIntake() {return new outtakeIntake();}
    public Action extendIntake() {return new extendIntake();}
    public Action extendIntakeHalf() {return new extendIntakeHalf();}
    public Action extendIntakeSecondSample() {return new extendIntakeSecondSample();}
    public Action extendIntakeThirdSample() {return new extendIntakeThirdSample();}
    public Action retractIntake() {return new retractIntake();}
    public Action intakeSample() {return new intakeSample();}
    public Action outtakeSample() {return new outtakeSample();}
    public Action stopIntake() {return new stopIntake();}
    public Action updateSlides() {return new updateSlides();}
    public Action stopSlides() {return new stopSlides();}
    public Action startSlides() {return new startSlides();}
}
