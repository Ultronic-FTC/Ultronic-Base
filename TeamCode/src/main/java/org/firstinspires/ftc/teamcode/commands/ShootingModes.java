package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

@Configurable
public final class ShootingModes {

    // Starting values from the 2026 DECODE pose-based shooter calculation.
    public static double rpmA = 0.0107315;
    public static double rpmB = 1.936;
    public static double rpmC = 847.69141;
    public static double minimumRPM = 1000.0;
    public static double maximumRPM = 2000.0;

    private ShootingModes() {}

    public static Command poseBased(Drive drive, Shooter shooter,
                                    DoubleSupplier x, DoubleSupplier y,
                                    BooleanSupplier fieldCentric) {
        return Commands.parallel(
                drive.aimAtGoal(x, y, fieldCentric),
                shooter.setTarget(() -> poseRPM(drive)));
    }

    private static double poseRPM(Drive drive) {
        double distance = drive.getDistanceToGoal();
        if (!Double.isFinite(distance)) {
            return ShooterConstants.shootVelocity;
        }
        return MathUtil.clamp(
                rpmA * distance * distance + rpmB * distance + rpmC,
                minimumRPM,
                maximumRPM);
    }
}
