package org.firstinspires.ftc.outreachRobotCode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp (name = "outReachTeleOp")

public class teleOp extends OpMode {
    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;

    DcMotorEx armMotor;
    DcMotorEx turretMotor;

    Servo slideServo;
    CRServo intakeServo;

    public void init() {
        topLeft = hardwareMap.get(DcMotorEx.class,"topleft");
        bottomLeft = hardwareMap.get(DcMotorEx.class,"bottomleft");
        topRight = hardwareMap.get(DcMotorEx.class,"topright");
        bottomRight = hardwareMap.get(DcMotorEx.class,"bottomright");

        armMotor = hardwareMap.get(DcMotorEx.class,"armMotor");
        turretMotor = hardwareMap.get(DcMotorEx.class,"turretMotor");

        armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        topRight.setDirection(DcMotor.Direction.REVERSE);
        bottomRight.setDirection(DcMotor.Direction.REVERSE);

        DcMotorEx[] allMotors;
        allMotors = new DcMotorEx[]{topLeft, topRight, bottomRight, bottomLeft, turretMotor, armMotor};
        for (DcMotorEx motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }


        slideServo = hardwareMap.servo.get("slideServo");
        intakeServo = hardwareMap.crservo.get("intakeServo");

    }

    public void loop() {
        //Debug Code
        telemetry.addLine(String.format("Turret Encoder Position, %d", turretMotor.getCurrentPosition()));
        telemetry.addLine(String.format("Arm Encoder Position, %d", armMotor.getCurrentPosition()));
        telemetry.addLine(String.format("Slide Position, %f", slideServo.getPosition()));

        topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.75);
        bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.75);
        topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.75);
        bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.75);


        if (turretMotor.getCurrentPosition() > -960 && turretMotor.getCurrentPosition() < 860)
            turretMotor.setPower(gamepad2.right_stick_x * 0.5);
        else if (turretMotor.getCurrentPosition() < -960)
            turretMotor.setPower(Math.abs((gamepad2.right_stick_x * 0.5)));
        else if (turretMotor.getCurrentPosition() > 860)
            turretMotor.setPower(-Math.abs((gamepad2.right_stick_x * 0.5)));

        if (armMotor.getCurrentPosition() > -680 && turretMotor.getCurrentPosition() < 330)
            armMotor.setPower(gamepad2.left_stick_y * 0.5);
        else if (turretMotor.getCurrentPosition() < -680)
            turretMotor.setPower(Math.abs((gamepad2.left_stick_y * 0.5)));
        else if (turretMotor.getCurrentPosition() > 330)
            turretMotor.setPower(-Math.abs((gamepad2.left_stick_y * 0.5)));

        slideServo.setPosition(gamepad2.left_trigger * 0.31);
        if (gamepad2.dpad_up) intakeServo.setPower(1);
        else if (gamepad2.dpad_down) intakeServo.setPower(-1);
        else intakeServo.setPower(0);

        telemetry.update();
    }
}