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

    SampleDetectionPipeline stuff;
    YcRcBrTestPipeline newStuff;
    OpenCVInit pipeline;

    @Override
    public void init() {
        stuff = new SampleDetectionPipeline();
        newStuff = new YcRcBrTestPipeline();

        pipeline = new OpenCVInit(newStuff, hardwareMap, "Webcam 1");

        outtakeClaw = hardwareMap.servo.get("outtakeClaw");
        outtakeClaw.setDirection(Servo.Direction.REVERSE);
//        // outtakeClaw.setPosition(clawOpen);
    }

    @Override
    public void loop() {

        if (gamepad1.dpad_up) outtakeClaw.setPosition(clawOpen/*outtakeClaw.getPosition() + 0.001*/);
        if (gamepad1.dpad_down) outtakeClaw.setPosition(clawClosed/*outtakeClaw.getPosition() - 0.001*/);
<<<<<<< HEAD
//        for (SampleDetectionPipeline.AnalyzedStone stone : stuff.getDetectedStones()) {
//            telemetry.addLine(stone.x + " "+stone.y + " " + stone.color + " "+ stone.angle);
//        }
=======
        for (SampleDetectionPipeline.AnalyzedStone stone : stuff.getDetectedStones()) {
            telemetry.addLine(stone.toString());
        }
>>>>>>> 706902500de31d1720396a9b541f0663af2214ae

        telemetry.addData("Claw Pos:", outtakeClaw.getPosition());
        telemetry.update();
    }
}
