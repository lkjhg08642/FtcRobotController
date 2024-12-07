package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ConstantValues {
    //Intake
    public static final int INTAKE_ANGLE_DOWN = 25; //angle
    public static final int INTAKE_ANGLE_UP = 160; //angle
    public static final int EXTENDED_ANGLE_INIT = 355; //angle
    public static final int EXTENDED_ANGLE = 285; //angle
    public static final double INTAKE_POWER = 0.7; //power
    public static final double COLOR_SENSOR_DISTANCE = 3;
    public static final double COLOR_RED_THRESHOLD = 30;
    public static final double COLOR_HIGH_BLUE_THRESHOLD = 35;
    public static final double COLOR_LOW_BLUE_THRESHOLD = 20;

    //OUTTAKE
    public static final int OUTTAKE_ANGLE_INIT = 280; //angle        MAKE THIS ANGLE BIGGER AGAIN AFTER BLOCKER REPRINT
    public static final int OUTTAKE_HIGH_BASKET = 88; //old angle: 118 angle
    public static final int OUTTAKE_LOW_BASKET = 115; //angle
    public static final int OUTTAKE_FIRST_SPECIMIN = 0; //angle
    public static final int WRIST_ANGLE_INIT = 15; //angle
    public static final int WRIST_ANGLE_STRAIGHT = 295; //angle
    public static final int CLAW_OPEN = 6; //angle
    public static final int CLAW_CLOSED = 16; //angle
    public static final int BOTTOM_POS = 2; //ticks
    public static final int FIRST_SPECIMIN_POS = 338; //ticks
    public static final int HIGH_BASKET_POS = 1865; //ticks
    public static final int LOW_BASKET_POS = 850; //ticks
    public static final int UP_HANG_POS = 405; //ticks
    public static final int LOW_HANG_POS = 0; //ticks
    public static final int ARM_SLIDE_HEIGHT_THRESHOLD = 200; //ticks

    //DT
    public static final double SLOWMODE = 0.25;

    //Timers
    public static final double TIME_INTAKE_OUT = 0.5; //seconds
    public static final double TIME_CLAW_CLOSE = 0.5; //seconds
    public static final double TIME_OUTTAKE_FOLD = 1; //seconds

    public static final double P = 0.005, I = 0.0, D = 0.0;
}
