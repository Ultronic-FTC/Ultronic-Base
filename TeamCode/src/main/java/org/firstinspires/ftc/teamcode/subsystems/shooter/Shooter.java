package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.lib.ftclib.hardware.motors.Motor;
import org.firstinspires.ftc.teamcode.lib.ftclib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.lib.util.KTelemetry;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Shooter extends SubsystemBase {

    private final KTelemetry telemetry;
    private final MotorEx leftMotor, rightMotor;
    private final PIDController pid;

    private DoubleSupplier targetSupplier = () -> 0.0;
    private double panelTarget = ShooterConstants.target;
    private double targetRPM, leftRPM, rightRPM, power;

    public Shooter(HardwareMap hwMap, KTelemetry telemetry) {
        this.telemetry = telemetry;

        leftMotor = new MotorEx(hwMap, "LFLY");
        rightMotor = new MotorEx(hwMap, "RFLY");

        leftMotor.setInverted(false);
        rightMotor.setInverted(true);
        leftMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        rightMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        leftMotor.setCachingTolerance(0.005);
        rightMotor.setCachingTolerance(0.005);

        pid = new PIDController(ShooterConstants.kp, ShooterConstants.ki, ShooterConstants.kd);
    }

    @Override
    public void periodic() {
        pid.setPID(ShooterConstants.kp, ShooterConstants.ki, ShooterConstants.kd);

        if (panelTarget != ShooterConstants.target) {
            panelTarget = ShooterConstants.target;
            targetSupplier = () -> ShooterConstants.target;
        }

        targetRPM = Math.max(0.0, targetSupplier.getAsDouble());
        double leftTicksPerSecond = leftMotor.getCorrectedVelocity();
        double rightTicksPerSecond = rightMotor.getCorrectedVelocity();
        leftRPM = ticksToRPM(leftTicksPerSecond);
        rightRPM = ticksToRPM(rightTicksPerSecond);

        if (targetRPM == 0.0) {
            pid.reset();
            setPower(0.0);
        } else {
            double targetTicksPerSecond = rpmToTicksPerSecond(targetRPM);
            double feedforward = ShooterConstants.ks
                    + ShooterConstants.kv * targetTicksPerSecond
                    + ShooterConstants.kf;
            setPower(MathUtil.clamp(
                    pid.calculate(rightTicksPerSecond, targetTicksPerSecond) + feedforward,
                    -0.5,
                    1.0
            ));
        }

        telemetry.addLine("Shooter");
        telemetry.addData("Shooter Target RPM", targetRPM);
        telemetry.addData("Shooter Left RPM", leftRPM);
        telemetry.addData("Shooter Right RPM", rightRPM);
        telemetry.addData("Shooter Power", power);
        telemetry.addData("Shooter Ready", isAtSetpoint());
    }

    private void setPower(double power) {
        this.power = power;
        leftMotor.set(power);
        rightMotor.set(power);
    }

    private static double rpmToTicksPerSecond(double rpm) {
        return rpm * ShooterConstants.ticksPerMotorRevolution
                * ShooterConstants.motorRevolutionsPerFlywheelRevolution / 60.0;
    }

    private static double ticksToRPM(double ticksPerSecond) {
        return ticksPerSecond * 60.0
                / ShooterConstants.ticksPerMotorRevolution
                / ShooterConstants.motorRevolutionsPerFlywheelRevolution;
    }

    public Command setTarget(DoubleSupplier rpm) {
        return Commands.runOnce(() -> targetSupplier = rpm, this);
    }

    public Command setTarget(double rpm) {
        return setTarget(() -> rpm);
    }

    public Command stop() {
        return setTarget(0.0);
    }

    public boolean isAtSetpoint() {
        return targetRPM > 0.0
                && rightRPM >= targetRPM - ShooterConstants.velocityTolerance
                && rightRPM <= targetRPM + ShooterConstants.velocityTolerance;
    }

    public BooleanSupplier atSetpoint() {
        return this::isAtSetpoint;
    }

    public BooleanSupplier shooterRunning() {
        return () -> Math.abs(power) > 0.1;
    }
}
