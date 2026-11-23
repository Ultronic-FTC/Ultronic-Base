package org.firstinspires.ftc.teamcode.subsystems.drive;

import static org.firstinspires.ftc.teamcode.subsystems.drive.TeleConstants.teleOP_Squid_P;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;


import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.lib.controller.SquIDController;
import org.firstinspires.ftc.teamcode.lib.util.KTelemetry;
import org.firstinspires.ftc.teamcode.commands.PoseStorage;
import org.firstinspires.ftc.teamcode.commands.TuneablePose;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.MathUtil;

public class Drive extends SubsystemBase {
    private final Follower drive;
    private final KTelemetry telemetry;

    private SquIDController headingTelePID;

    private boolean lowerGoal = true;
    private double aimGoalX, aimGoalY, aimHeadingDegrees, aimErrorDegrees;


    private double distanceToGoal = 0;

    public Drive(HardwareMap hwMap, KTelemetry telemetry) {
        drive = Constants.create(hwMap);

//        drive.followPath(new Path(new BezierPoint(new Pose())));
        this.telemetry = telemetry;

        headingTelePID = new SquIDController(teleOP_Squid_P);
        headingTelePID.enableContinuousInput(-180.0, 180.0);
    }

    @Override
    public void periodic() {
        try {
            headingTelePID.setP(teleOP_Squid_P);

            drive.update();

            /*
            telemetry.addData("Pose: X", drive.pose().x());
            telemetry.addData("Pose: Y", drive.pose().y());
            telemetry.addData("Pose: Heading", drive.pose().heading());
            telemetry.addData("Pose: Heading Deg", Math.toDegrees(drive.pose().heading()));


             */
            Velocity velocity = drive.velocity();
            /*
            telemetry.addData("Vel: X", velocity.vx);
            telemetry.addData("Vel: Y", velocity.vy);
            telemetry.addData("Vel: Heading", velocity.omega);
            telemetry.addData("Vel: Speed", Math.hypot(velocity.vx, velocity.vy));

             */

        } catch (Exception e) {
            telemetry.addData("Drive ERROR", e.getClass().getSimpleName() + ": " + e.getMessage());
        }
    }

    public void setPose(Pose pose) {
        drive.setPose(pose);
    }

    public void startTeleopDrive() {
        drive.manual();
    }

    private void applyDrive(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier rotationSupplier, BooleanSupplier isFieldCentric) {
        if (isFieldCentric.getAsBoolean()) {
            DrivePowers powers = ManualDrive.fieldCentric(xSupplier.getAsDouble() , ySupplier.getAsDouble(), rotationSupplier.getAsDouble(),drive.pose().heading());
            drive.manual(powers);

        } else {
            drive.manual(xSupplier.getAsDouble(), ySupplier.getAsDouble(),rotationSupplier.getAsDouble());
        }
    }

    public Pose getPose() {
        return drive.pose();
    }

    public Vector getVelocity() {
        return drive.velocity().toVector();
    }

    public boolean isStill() {
        return Math.hypot(drive.velocity().vx,drive.velocity().vy) < 0.1 && Math.abs(drive.velocity().omega) < 0.1;
    }

    public double getXVelocity() {
        return drive.velocity().vx;
    }

    public double getYVelocity() {
        return drive.velocity().vy;

    }


    public double getHeadingVelocity() {
        return drive.velocity().omega;
    }

    public Pose getDesiredPose() {
        return drive.closestPose();
    }

    public double getPathT() {
        return drive.completion();
    }

    private void startPath(Path path) {
        drive.follow(path);
    }

    public Command drive(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation, BooleanSupplier fieldCentric) {
        return Commands.runOnce(this::startTeleopDrive, this).andThen(
                Commands.run(() -> applyDrive(x, y, rotation, fieldCentric), this));
    }

    public Command aimAtGoal(DoubleSupplier x, DoubleSupplier y, BooleanSupplier fieldCentric) {
        return Commands.runOnce(this::startTeleopDrive, this).andThen(
                Commands.run(() -> applyDrive(x, y, this::aimPower, fieldCentric), this));
    }

    private double aimPower() {
        Pose pose = getPose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) {
            return 0.0;
        }

        updateAimGoal(pose);
        aimHeadingDegrees = Math.toDegrees(Math.atan2(aimGoalY - pose.y(), aimGoalX - pose.x()))
                + TeleConstants.shooterHeadingOffsetDegrees;
        aimErrorDegrees = MathUtil.inputModulus(
                aimHeadingDegrees - Math.toDegrees(pose.heading()), -180.0, 180.0);

        if (Math.abs(aimErrorDegrees) <= TeleConstants.aimToleranceDegrees) {
            return 0.0;
        }

        return MathUtil.clamp(
                headingTelePID.calculate(aimHeadingDegrees, Math.toDegrees(pose.heading())),
                -TeleConstants.maxAimPower,
                TeleConstants.maxAimPower);
    }

    private void updateAimGoal(Pose pose) {
        double halfField = TeleConstants.fieldSize / 2.0;
        double halfDeadband = TeleConstants.sideSwitchDeadband / 2.0;

        if (pose.y() < halfField - halfDeadband) {
            lowerGoal = true;
        } else if (pose.y() > halfField + halfDeadband) {
            lowerGoal = false;
        }

        aimGoalX = TeleConstants.goalX;
        aimGoalY = TeleConstants.goalY(lowerGoal);
    }

    public double getDistanceToGoal() {
        Pose pose = getPose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())) {
            return Double.NaN;
        }
        updateAimGoal(pose);
        return Math.hypot(aimGoalX - pose.x(), aimGoalY - pose.y());
    }

    public Command driveToPose(Supplier<Pose> pose) {
        return followPath(() -> {
            Pose current = getPose();
            Pose target = pose.get();
            return Paths.line(current, target).linear(current, target);
        });
    }

    public Command driveToPose(Supplier<Pose> pose, Command command, DoubleSupplier activationPoint) {
        return Commands.parallel(
                driveToPose(pose),
                Commands.sequence(
                        Commands.waitUntil(() -> getPathT() > activationPoint.getAsDouble()),
                        command));
    }

    public Command driveNearPoint(Supplier<Pose> pose, double radiusInches) {
        return Commands.runOnce(() -> {
            Pose current = getPose();
            Pose target = pose.get();
            startPath(Paths.line(current, target).linear(current, target));
        }, this).andThen(Commands.waitUntil(() -> {
            Pose current = getPose();
            Pose target = pose.get();
            double dx = current.x() - target.x();
            double dy = current.y() - target.y();
            return dx * dx + dy * dy <= radiusInches * radiusInches;
        }));
    }

    public Command driveTangential(boolean reversed, TuneablePose endPose, TuneablePose... controlPoints) {
        return Commands.runOnce(() -> {
            List<Pose> poses = new ArrayList<>();
            poses.add(getPose());
            for (TuneablePose controlPoint : controlPoints) {
                poses.add(controlPoint.getPose());
            }
            poses.add(endPose.getPose());

            Path path = Paths.curve(poses.toArray(new Pose[0]));
            startPath(reversed ? path.reverseTangent() : path.tangent());
        }, this).andThen(Commands.waitUntil(this::isFinished));
    }

    public Command driveTangentialNear(boolean reversed, double radiusInches,
                                       TuneablePose endPose, TuneablePose... controlPoints) {
        return Commands.runOnce(() -> {
            List<Pose> poses = new ArrayList<>();
            poses.add(getPose());
            for (TuneablePose controlPoint : controlPoints) {
                poses.add(controlPoint.getPose());
            }
            poses.add(endPose.getPose());

            Path path = Paths.curve(poses.toArray(new Pose[0]));
            startPath(reversed ? path.reverseTangent() : path.tangent());
        }, this).andThen(Commands.waitUntil(() -> {
            Pose current = getPose();
            Pose target = endPose.getPose();
            double dx = current.x() - target.x();
            double dy = current.y() - target.y();
            return dx * dx + dy * dy <= radiusInches * radiusInches;
        }));
    }

    @SafeVarargs
    public final Command driveLinear(Supplier<Pose> endPose, DoubleSupplier endHeading,
                                     Supplier<Pose>... controlPoints) {
        return Commands.runOnce(() -> {
            Pose startPose = getPose();
            List<Pose> poses = new ArrayList<>();
            poses.add(startPose);
            for (Supplier<Pose> controlPoint : controlPoints) {
                poses.add(controlPoint.get());
            }
            poses.add(endPose.get());

            Path path = poses.size() > 2
                    ? Paths.curve(poses.toArray(new Pose[0]))
                    : Paths.line(startPose, endPose.get());
            startPath(path.linear(startPose.heading(), endHeading.getAsDouble()));
        }, this).andThen(Commands.waitUntil(this::isFinished));
    }

    public Command setPose(Supplier<Pose> pose) {
        return Commands.runOnce(() -> setPose(pose.get()), this);
    }

    public Command setHeading(DoubleSupplier heading) {
        return Commands.runOnce(() -> {
            Pose current = getPose();
            setPose(new Pose(current.x(), current.y(), heading.getAsDouble()));
        }, this);
    }

    public Command turn(DoubleSupplier angleDegrees) {
        return Commands.runOnce(() -> {
            Pose current = getPose();
            drive.hold(new Pose(
                    current.x(),
                    current.y(),
                    current.heading() + Math.toRadians(angleDegrees.getAsDouble())));
        }, this).andThen(Commands.waitUntil(this::isFinished));
    }

    public Command setPoseStorage(Supplier<Pose> pose) {
        return Commands.runOnce(() -> PoseStorage.currentPose = pose.get(), this);
    }

    public boolean isFinished() {
        return !drive.isBusy();
    }

    public boolean headingIsFinished() {
        // Angle.error is normalizeSigned(b - a), so it is signed over (-pi, pi]. Without the
        // abs() every negative error reads as finished.
        return Math.abs(Angle.error(drive.pose().heading(), drive.closestPose().heading())) < 0.015; // Adjust this threshold as needed
    }

    public double speed(){
        return Math.abs(drive.velocity().vx)+Math.abs(drive.velocity().vy);

    }

    public Command followPath(Pose startPose, Path path) {
        return Commands.runOnce(() -> setPose(startPose), this)
                .andThen(Commands.runOnce(() -> startPath(path), this));
    }

    public Command followPath(Path path) {
        return Commands.runOnce(() -> startPath(path), this)
                .andThen(Commands.waitUntil(this::isFinished));
    }

    public Command followPath(Supplier<Path> path) {
        return Commands.runOnce(() -> startPath(path.get()), this)
                .andThen(Commands.waitUntil(this::isFinished));
    }
    public Follower getFollower() {
        return drive;
    }

    public void resetPinpoint() throws InterruptedException {
        drive.localizer.setHeading(0.0);
    }
}
