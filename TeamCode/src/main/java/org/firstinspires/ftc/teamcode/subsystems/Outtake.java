package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDCoefficients;

import org.firstinspires.ftc.teamcode.ConstantValues;

public class Outtake {

    private PIDController pidController;
    private int targetPos;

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

        pidController.setPID(ConstantValues.P, ConstantValues.I, ConstantValues.D);

        targetPos = ConstantValues.BOTTOM_POS;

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

}
