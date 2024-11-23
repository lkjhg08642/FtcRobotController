package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.ActuatorValues;

public class Outtake {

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
        topSlideMotor.setRunMode(Motor.RunMode.PositionControl);

        rightArm = new SimpleServo(hardwareMap, "rightArm", 0, 355);
        leftArm = new SimpleServo(hardwareMap, "leftArm", 0, 355);

        claw = new SimpleServo(hardwareMap, "claw", 0, 355);

        rightArm.setInverted(true);

        claw.turnToAngle(ActuatorValues.CLAW_OPEN);


    }

}
