package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;


@TeleOp(name = "Prototype")
public class protoypeTests extends OpMode {

    // Servos
    Servo outtakeClaw;
    final double clawOpen = 0;
    final double clawClosed = 0.17;

    @Override
    public void init() {
        outtakeClaw = hardwareMap.servo.get("outtakeClaw");
        outtakeClaw.setDirection(Servo.Direction.REVERSE);
        outtakeClaw.setPosition(clawOpen);
    }

    @Override
    public void loop() {

        if (gamepad1.dpad_up) outtakeClaw.setPosition(clawOpen/*outtakeClaw.getPosition() + 0.001*/);
        if (gamepad1.dpad_down) outtakeClaw.setPosition(clawClosed/*outtakeClaw.getPosition() - 0.001*/);
        telemetry.addData("Claw Pos:", outtakeClaw.getPosition());
    }
}
