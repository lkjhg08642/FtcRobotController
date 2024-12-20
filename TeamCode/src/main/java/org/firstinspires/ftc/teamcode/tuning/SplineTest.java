package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.TankDrive;

public final class SplineTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Pose2d beginPose = new Pose2d(0, 0, Math.toRadians(0));
        if (TuningOpModes.DRIVE_CLASS.equals(MecanumDrive.class)) {
            MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);

            waitForStart();

            Actions.runBlocking(
                    drive.actionBuilder(beginPose)
                            //.turnTo(Math.toRadians(90))
                            //.lineToY(30)
<<<<<<< Updated upstream
                            .strafeTo(new Vector2d(39, 30))
//                            .setTangent(Math.toRadians(0))
//                            .splineToConstantHeading(new Vector2d(-32, 32), Math.toRadians(90))
=======
                            //.strafeTo(new Vector2d(24, -24))
//                            .setTangent(Math.toRadians(0))
                            .strafeTo(new Vector2d(30, 30))
<<<<<<< Updated upstream
>>>>>>> Stashed changes
=======
>>>>>>> Stashed changes
                            .build());
            sleep(5000);
        }
    }
}
