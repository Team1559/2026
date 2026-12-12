package frc.lib.subsystem.swerve;

import static org.wpilib.units.Units.MetersPerSecond;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public interface SwerveModule {

    /**
     * Sets the speed of the wheel.
     *
     * @param speed the desired wheel speed in meters per second
     */
    void setSpeed(LinearVelocity speed);

    /**
     * Sets the target direction for the wheel
     *
     * @param angle the desired angle of the wheel
     */
    void setAngle(Rotation2d angle);

    /**
     * @return The location of the wheel relative to the origin of the robot in
     *         meters
     */
    Translation2d getLocation();

    void neutralOutput();

    default void setState(SwerveModuleVelocity state) {
        setAngle(state.angle);
        setSpeed(MetersPerSecond.of(state.velocity));
    }

    default SwerveModuleVelocity getState() {
        return new SwerveModuleVelocity(getVelocity(), getAngle());
    }

    default SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDistance(), getAngle());
    }

    LinearVelocity getVelocity();

    Rotation2d getAngle();

    Distance getDistance();
}
