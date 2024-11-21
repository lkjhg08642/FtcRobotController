package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.UltrasonicSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;


@TeleOp(name = "teleop")
public class teleop extends OpMode {
    SimpleServo intakeAngle;
    DcMotor intakeMotor;
    double angle;

    @Override
    public void init() {
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        intakeAngle.setInverted(true);
        intakeAngle.setPosition(0);
    }

    @Override
    public void loop() {
        intakeMotor.setPower(gamepad1.right_stick_y*0.65);
        if (gamepad1.dpad_up){
            angle += 0.001;
        }
        if (gamepad1.dpad_down){
            angle -= 0.001;
        }
        intakeAngle.setPosition(angle);
        telemetry.addData("intake power:", intakeMotor.getPower());
        telemetry.addData("intae angle:", intakeAngle.getPosition());
        telemetry.update();
    }

}