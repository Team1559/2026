package frc.lib.subsystem.swerve;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

import frc.lib.transformer.Channel;
import frc.lib.transformer.Input;

public class DriveSteerSwerveModule implements SwerveModule {
    private final Channel<Rotation2d> steerAngle;
    private final Runnable neutralSteering;

    private final Channel<LinearVelocity> driveVelocity;
    private final Runnable neutralDriving;
    private final Input<Distance> driveDistance;

    private final Translation2d location;

    public DriveSteerSwerveModule(
            Translation2d location,
            Channel<Rotation2d> steerAngle,
            Channel<LinearVelocity> driveVelocity,
            Input<Distance> driveDistance,
            Runnable neutralSteering,
            Runnable neutralDriving) {

        this.location = location;
        this.steerAngle = steerAngle;
        this.neutralSteering = neutralSteering;

        this.driveVelocity = driveVelocity;
        this.driveDistance = driveDistance;
        this.neutralDriving = neutralDriving;
    }

    @Override
    public void setSpeed(LinearVelocity speed) {
        driveVelocity.set(speed);
    }

    @Override
    public void setAngle(Rotation2d angle) {
        steerAngle.set(angle);
    }

    @Override
    public void neutralOutput() {
        neutralSteering.run();
        neutralDriving.run();
    }

    @Override
    public Translation2d getLocation() {
        return location;
    }

    @Override
    public LinearVelocity getVelocity() {
        return driveVelocity.get();
    }

    @Override
    public Rotation2d getAngle() {
        return steerAngle.get();
    }

    @Override
    public Distance getDistance() {
        return driveDistance.get();
    }
}
