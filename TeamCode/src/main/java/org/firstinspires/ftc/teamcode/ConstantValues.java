package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ConstantValues {
    //Intake
    public static int INTAKE_DOWN_ANGLE = 2; //angle
    public static int INTAKE_UP_ANGLE = 64; //angle
    public static int INTAKE_INIT_POS = 0; //Ticks
    public static int INTAKE_EXTENDED_HALF_POS = 815; //Ticks
    public static int INTAKE_EXTENDED_POS = 1630; //Ticks
    public static double INTAKE_POWER = 1; //power
    public static double COLOR_SENSOR_DISTANCE = 10; //CM
    public static double COLOR_RED_THRESHOLD_FOR_YELLOW = 350;
    public static double COLOR_RED_THRESHOLD_FOR_RED = 200;


    //OUTTAKE
    public static int OUTTAKE_ANGLE_INIT = 0; //angle        MAKE THIS ANGLE BIGGER AGAIN AFTER BLOCKER REPRINT
    public static int OUTTAKE_HIGH_BASKET = 210; //old angle: 118 angle
    public static int OUTTAKE_LOW_BASKET = 94; //angle
    public static int OUTTAKE_SPECIMEN_DEPOSIT = 260; //angle
    public static int OUTTAKE_SPECIMEN_INTAKE = 34; //angle
    public static int OUTTAKE_EXTENSTION_INIT = 3; //angle
    public static int OUTTAKE_EXTENSTION_FULL = 90; //angle

    public static int WRIST_ANGLE_INIT = 5; //angle
    public static int WRIST_ANGLE_DEPOSIT = 130; //angle
    public static int WRIST_ANGLE_SPECIMEN = 245; //angle
    public static int WRIST_ANGLE_STRAIGHT = 344; //angle
    public static int CLAW_OPEN_ANGLE = 6; //angle
    public static int CLAW_SPECIMEN_ANGLE = 0;
    public static int CLAW_CLOSED_ANGLE = 45; //angle
    public static int BOTTOM_POS = 80; //ticks
    public static int SECOND_SPECIMIN_POS = 902; //ticks
    public static int HIGH_BASKET_POS = 2635; //ticks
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
    public static double TIME_CLAW_CLOSE = 0.15; //seconds
    public static double TIME_OUTTAKE_FOLD = 0.6; //seconds

    public static double OUTTAKE_P = 0.005, OUTTAKE_I = 0.0, OUTTAKE_D = 0.0;
    public static double INTAKE_P = 0.005, INTAKE_I = 0.0, INTAKE_D = 0.0;
    public static double BASE_BATTERY_POWER = 14;
}
