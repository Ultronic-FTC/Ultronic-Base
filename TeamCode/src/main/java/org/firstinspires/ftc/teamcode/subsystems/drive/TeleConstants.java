package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TeleConstants {

    // SquID uses heading error in degrees, matching the 2026 DECODE seek controller.
    public static double teleOP_Squid_P = 0.05;
    public static double maxAimPower = 0.8;
    public static double aimToleranceDegrees = 1.0;

    public static double fieldSize = 144.0;
    public static double sideSwitchDeadband = 4.0;
    public static double goalX = 58.5;
    public static double upperGoalY = 88.0;
    public static double shooterHeadingOffsetDegrees = 0.0;

    public static double goalY(boolean lowerSide) {
        return lowerSide ? fieldSize - upperGoalY : upperGoalY;
    }


    public static double heading_angle_threshold = 20;
    public static double heading_power_threshold = 2;

    public static double max_heading_power = 0.1;


    public static double slow_transfer = 0.5;


    public static double pollen_transfer_time = 0.3;



}
