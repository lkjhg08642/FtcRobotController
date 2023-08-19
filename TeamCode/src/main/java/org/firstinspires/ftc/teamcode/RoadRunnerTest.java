package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.drive.PenguinRobotConfig;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

@Autonomous (name = "TestingTest")
public class RoadRunnerTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        PenguinRobotConfig drive = new PenguinRobotConfig(hardwareMap);

        Pose2d startingPosition = new Pose2d(12,-12,Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence full = drive.trajectorySequenceBuilder(startingPosition)
                .splineTo(new Vector2d(24,36),Math.toRadians(0))
                .turn(Math.toRadians(180))
                .lineToLinearHeading(new Pose2d(10,-42,Math.toRadians(0)))
                .build();


        waitForStart();

    if (opModeIsActive()){
        drive.followTrajectorySequence(full);
        }
    }
}
