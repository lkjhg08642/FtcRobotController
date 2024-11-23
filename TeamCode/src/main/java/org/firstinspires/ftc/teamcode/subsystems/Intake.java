package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.ActuatorValues;

public class Intake {

    private SimpleServo intakeAngle;
    private SimpleServo intakeExtension;
    private Motor intakeMotor;

    public Intake(HardwareMap hardwareMap) {
        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);
        intakeMotor = new Motor(hardwareMap, "intakeMotor");

        intakeAngle.turnToAngle(ActuatorValues.INTAKE_ANGLE_UP);
        intakeExtension.setPosition(ActuatorValues.EXTENDED_ANGLE);

        intakeMotor.setRunMode(Motor.RunMode.RawPower);
    }

    public class raiseIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE);
            return true;
        }
    }

    public class lowerIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeExtension.turnToAngle(ActuatorValues.INTAKE_ANGLE_DOWN);
            return true;
        }
    }

    public class extendIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeExtension.turnToAngle(ActuatorValues.EXTENDED_ANGLE);
            return true;
        }
    }
    public class retractIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeExtension.turnToAngle(ActuatorValues.INTAKE_ANGLE_DOWN);
            return true;
        }
    }

    public class intakeSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeMotor.set(ActuatorValues.INTAKE_POWER);
            return true;
        }
    }

    public class outtakeSample implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            intakeMotor.set(-1);
            return true;
        }
    }

    public Action raiseIntake() {return new raiseIntake();}
    public Action lowerIntake() {return new lowerIntake();}
    public Action extendIntake() {return new extendIntake();}
    public Action retractIntake() {return new retractIntake();}
    public Action intakeSample() {return new intakeSample();}
}
