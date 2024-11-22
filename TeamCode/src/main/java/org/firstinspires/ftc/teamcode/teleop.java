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

    public interface AcuatorValues {
        int INTAKE_ANGLE = 155;
        int OUTTAKE_ANGLE = 0;

        int CLAW_OPEN = 0;
        int CLAW_CLOSED = 16;
    }

    SimpleServo intakeAngle;
    SimpleServo claw;
    SimpleServo intakeExtension;
    DcMotor intakeMotor;
    double angle = 1;

    @Override
    public void init() {


        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");

        intakeAngle = new SimpleServo(hardwareMap, "intakeAngle", 0, 355);
        claw = new SimpleServo(hardwareMap, "claw", 0, 100);
        intakeExtension = new SimpleServo(hardwareMap, "intakeExtension", 20, 355);

        intakeAngle.setInverted(true);
        intakeAngle.turnToAngle(AcuatorValues.INTAKE_ANGLE);
        claw.setInverted(true);
        claw.setPosition(0);
        intakeExtension.setInverted(true);
        intakeExtension.setPosition(angle);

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
        intakeExtension.setPosition(angle);
        telemetry.addData("intake power:", intakeMotor.getPower());
        telemetry.addData("intae angle:", intakeExtension.getAngle());
        telemetry.update();
        //338.67
    }

}