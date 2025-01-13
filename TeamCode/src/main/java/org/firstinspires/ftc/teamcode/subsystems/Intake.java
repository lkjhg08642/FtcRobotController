package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.ConstantValues;

public class Intake {

    private SimpleServo intakeAngle;
    private SimpleServo intakeExtension;
    private Motor intakeMotor;
    private ColorRangeSensor sampleDetector;

    public Intake(HardwareMap hardwareMap) {
        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
        intakeMotor = new Motor(hardwareMap, "intakeMotor");

        sampleDetector = hardwareMap.get(ColorRangeSensor.class, "ColorSensor");

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(ConstantValues.INTAKE_ANGLE_UP);
        intakeExtension.setInverted(true);
        intakeExtension.setPosition(ConstantValues.EXTENDED_ANGLE_INIT);

        intakeMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setRunMode(Motor.RunMode.RawPower);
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
            intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE);
            return false;
        }
    }
    public class retractIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeExtension.turnToAngle(ConstantValues.EXTENDED_ANGLE_INIT);
            return false;
        }
    }

    public class intakeSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeMotor.set(-ConstantValues.INTAKE_POWER);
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

    public Action raiseIntake() {return new raiseIntake();}
    public Action lowerIntake() {return new lowerIntake();}
    public Action outtakeIntake() {return new outtakeIntake();}
    public Action extendIntake() {return new extendIntake();}
    public Action retractIntake() {return new retractIntake();}
    public Action intakeSample() {return new intakeSample();}
    public Action outtakeSample() {return new outtakeSample();}
    public Action stopIntake() {return new stopIntake();}
}
