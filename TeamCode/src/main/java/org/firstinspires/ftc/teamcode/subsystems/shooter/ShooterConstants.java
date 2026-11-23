package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConstants {

    public static double ticksPerMotorRevolution = 28.0;
    public static double motorRevolutionsPerFlywheelRevolution = 2.6;

    public static double kp = 0.001;
    public static double ki = 0.0;
    public static double kd = 0.0;
    public static double ks = 0.0;
    public static double kv = 0.00037;
    public static double kf = 0.0;

    public static double velocityTolerance = 30.0;
    public static double target = 0.0;
    public static double shootVelocity = 1600.0;
}
