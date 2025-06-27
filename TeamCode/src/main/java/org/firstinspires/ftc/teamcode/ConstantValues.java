package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ConstantValues {
    //Intake
    public static int INTAKE_DOWN_ANGLE = 3; //angle
    public static int INTAKE_UP_ANGLE = 64; //angle
    public static int INTAKE_INIT_POS = -20; //Ticks
    public static int INTAKE_EXTENDED_HALF_POS = 815; //Ticks
    public static int INTAKE_EXTENDED_POS = 1630; //Ticks 1630
    public static double INTAKE_POWER = 0.8; //power
    public static double COLOR_SENSOR_DISTANCE = 10; //CM
    public static double COLOR_RED_THRESHOLD_FOR_YELLOW = 350;
    public static double COLOR_RED_THRESHOLD_FOR_RED = 200;


    //OUTTAKE
    public static int OUTTAKE_ANGLE_INIT = 0; //angle        MAKE THIS ANGLE BIGGER AGAIN AFTER BLOCKER REPRINT
    public static int OUTTAKE_HIGH_BASKET = 190; //old angle: 118 angle
    public static int OUTTAKE_LOW_BASKET = 94; //angle
    public static int OUTTAKE_SPECIMEN_DEPOSIT = 250; //angle
    public static int OUTTAKE_SPECIMEN_INTAKE = 21; //angle
    public static int OUTTAKE_EXTENSTION_INIT = 0; //angle
    public static int OUTTAKE_EXTENSTION_FULL = 100; //angle

    public static int WRIST_ANGLE_INIT = 3; //angle
    public static int WRIST_ANGLE_DEPOSIT = 175; //angle
    public static int WRIST_ANGLE_SPECIMEN = 20; //angle
    public static int WRIST_ANGLE_STRAIGHT = 150; //angle
    public static int CLAW_OPEN_ANGLE = 4; //angle
    public static int CLAW_SPECIMEN_ANGLE = 0;
    public static int CLAW_CLOSED_ANGLE = 45; //angle
    public static int BOTTOM_POS = 60; //ticks
    public static int SECOND_SPECIMIN_POS = 2300; //ticks
    public static int HIGH_BASKET_POS = 2950; //ticks
    public static int LOW_BASKET_POS = 1125; //ticks
    public static int UP_HANG_POS = 1220; //ticks 1220
    public static int HIGHEST_HANG_POS = 2640; // ticks
    public static int LOW_HANG_POS = 730; //ticks 720
    public static int ARM_SLIDE_HEIGHT_THRESHOLD = 305; //ticks

    //Hang
    public static int HOOK_INIT_POS = 0; //angle
    public static int RIGHT_HOOK_UP_POS = 270; //angle
    public static int LEFT_HOOK_UP_POS = 250; //angle

    //DT
    public static double SLOWMODE = 0.4;

    //Timers
    public static double TIME_INTAKE_OUT = 0.5; //seconds
    public static double TIME_CLAW_CLOSE = 10; //seconds
    public static double TIME_OUTTAKE_FOLD = 0.6; //seconds

    public static double OUTTAKE_P = 0.01, OUTTAKE_I = 0.0, OUTTAKE_D = 0.0;
    public static double INTAKE_P = 0.01, INTAKE_I = 0.0, INTAKE_D = 0.0;
    public static double BASE_BATTERY_POWER = 14;
}
