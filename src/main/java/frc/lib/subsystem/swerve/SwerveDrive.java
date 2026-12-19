package frc.lib.subsystem.swerve;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

import frc.lib.core.LoggableSubsystem;
import frc.lib.subsystem.vision.VisionConsumer;
import frc.lib.transformer.Input;

public class SwerveDrive extends LoggableSubsystem implements VisionConsumer {
    private final SwerveModule[] modules;
    private final SwerveDriveKinematics kinematics;
    private final SwerveDrivePoseEstimator estimator;
    private final Input<Rotation2d> gyroYaw;

    private final Field2d field;

    private double maxLinearAcceleration = Double.POSITIVE_INFINITY;
    private Rotation2d maxRotationalAcceleration = Rotation2d.fromRadians(Double.POSITIVE_INFINITY);

    private ChassisVelocities targetSpeed = new ChassisVelocities();

    private static final double ROBOT_PERIOD = 0.02;

    public SwerveDrive(String name, Input<Rotation2d> gyroYaw, SwerveModule... modules) {
        super(name);
        this.gyroYaw = gyroYaw;
        this.modules = modules;

        Translation2d[] locations = new Translation2d[this.modules.length];
        SwerveModulePosition[] positions = new SwerveModulePosition[this.modules.length];

        for (int i = 0; i < locations.length; i++) {
            locations[i] = this.modules[i].getLocation();
            positions[i] =
                    new SwerveModulePosition(
                            this.modules[i].getDistance(), this.modules[i].getAngle());
        }

        this.kinematics = new SwerveDriveKinematics(locations);
        this.estimator =
                new SwerveDrivePoseEstimator(
                        kinematics,
                        gyroYaw.get(),
                        positions,
                        MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.BLUE
                                ? new Pose2d(new Translation2d(), Rotation2d.fromDegrees(180))
                                : new Pose2d()); // Changed the initial rotation

        field = new Field2d();
        // SmartDashboard.putData("Field", field);  TODO: replace smart dashboard
    }

    public final void configureAuto(RobotConfig robotConfig) {
        AutoBuilder.configure(
                this::getPosition,
                this::resetPose,
                this::getCurrentSpeed,
                this::driveRobotOriented,
                new PPHolonomicDriveController(new PIDConstants(5), new PIDConstants(10)),
                robotConfig,
                () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
                this);
    }

    public void driveFieldOriented(ChassisVelocities speeds) {
        driveRobotOriented(speeds.toRobotRelative(getPosition().getRotation()));
    }

    public void stopDriving() {
        driveRobotOriented(new ChassisVelocities(0, 0, 0));
    }

    public void driveRobotOriented(ChassisVelocities speeds) {
        targetSpeed = speeds;
    }

    public Pose2d getPosition() {
        return estimator.getEstimatedPosition();
    }

    protected final SwerveModule[] getModules() {
        return modules.clone();
    }

    public ChassisVelocities getCurrentSpeed() {
        SwerveModuleVelocity[] states = new SwerveModuleVelocity[modules.length];
        for (int i = 0; i < states.length; i++) {
            states[i] = new SwerveModuleVelocity(modules[i].getVelocity(), modules[i].getAngle());
        }
        return kinematics.toChassisVelocities(states);
    }

    private SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
        for (int i = 0; i < positions.length; i++) {
            positions[i] =
                    new SwerveModulePosition(modules[i].getDistance(), modules[i].getAngle());
        }
        return positions;
    }

    public void setAccelerationLimits(
            double maxLinearAcceleration, Rotation2d maxRotationalAcceleration) {
        this.maxLinearAcceleration = maxLinearAcceleration;
        this.maxRotationalAcceleration = maxRotationalAcceleration;
    }

    @Override
    public void addVisionMeasurement(
            Pose2d estimatedPose2d, double timestamp, Matrix<N3, N1> standardDeviation) {
        estimator.addVisionMeasurement(estimatedPose2d, timestamp, standardDeviation);
    }

    @Override
    public void periodic() {
        super.periodic();
        drive();
        updateOdometry();
        log();
    }

    private void updateOdometry() {
        estimator.update(gyroYaw.get(), getModulePositions());
    }

    @SuppressWarnings("java:S1244") // We must check if numbers are -0
    private void drive() {
        ChassisVelocities currentChassisVelocities = getCurrentSpeed();

        Translation2d currentLinearVelocity =
                new Translation2d(currentChassisVelocities.vx, currentChassisVelocities.vy);
        Translation2d targetLinearVelocity = new Translation2d(targetSpeed.vx, targetSpeed.vy);
        Translation2d targetLinearAcceleration =
                targetLinearVelocity.minus(currentLinearVelocity).div(ROBOT_PERIOD);

        if (targetLinearAcceleration.getNorm() > maxLinearAcceleration) {
            targetLinearAcceleration =
                    targetLinearAcceleration
                            .div(targetLinearAcceleration.getNorm())
                            .times(maxLinearAcceleration);
        }

        targetLinearVelocity =
                currentLinearVelocity.plus(targetLinearAcceleration.times(ROBOT_PERIOD));

        Rotation2d currentRotationalVelocity =
                Rotation2d.fromRadians(currentChassisVelocities.omega);

        Rotation2d targetRotationalVelocity = Rotation2d.fromRadians(targetSpeed.omega);
        Rotation2d targetRotationalAcceleration =
                (Rotation2d.fromRadians(
                                targetRotationalVelocity.getRadians()
                                        - currentRotationalVelocity.getRadians()))
                        .div(ROBOT_PERIOD);

        // Use this math instead of WPIs built - in .plus() method, because the .plus()
        // method clamps the output from -pi to pi radians.
        if (targetRotationalAcceleration.getRadians() > maxRotationalAcceleration.getRadians()) {
            if (targetRotationalAcceleration.getRadians() > 0) {
                targetRotationalAcceleration = maxRotationalAcceleration;
            } else {
                targetRotationalAcceleration = maxRotationalAcceleration.times(-1);
            }
        }
        targetRotationalVelocity =
                Rotation2d.fromRadians(
                        currentRotationalVelocity.getRadians()
                                + (targetRotationalAcceleration.getRadians() * ROBOT_PERIOD));

        ChassisVelocities accelLimitedSpeeds =
                new ChassisVelocities(
                        targetLinearVelocity.getX(),
                        targetLinearVelocity.getY(),
                        targetRotationalVelocity.getRadians());

        logger().debug("TargetVelocity", accelLimitedSpeeds);

        if (accelLimitedSpeeds.vx == -0) {
            accelLimitedSpeeds.vx = 0;
        }
        if (accelLimitedSpeeds.vy == -0) {
            accelLimitedSpeeds.vy = 0;
        }
        if (accelLimitedSpeeds.omega == -0) {
            accelLimitedSpeeds.omega = 0;
        }

        SwerveModuleVelocity[] states = kinematics.toSwerveModuleVelocities(accelLimitedSpeeds);
        double minCos = 1;
        for (int i = 0; i < modules.length; i++) {
            double cos = Math.cos((modules[i].getAngle().minus(states[i].angle)).getRadians());
            minCos = Math.min(minCos, Math.abs(cos));
        }
        for (int i = 0; i < modules.length; i++) {
            states[i] = states[i].optimize(modules[i].getAngle());
            states[i].velocity *= minCos;
            modules[i].setState(states[i]);
        }
    }

    public void resetPose(Pose2d pose) {
        if (pose != null) {
            estimator.resetPose(pose);
        }
    }

    private void log() {
        SwerveModulePosition[] modulePositions = new SwerveModulePosition[modules.length];
        SwerveModuleVelocity[] moduleVelocities = new SwerveModuleVelocity[modules.length];
        for (int i = 0; i < modules.length; i++) {
            modulePositions[i] = modules[i].getPosition();
            moduleVelocities[i] = modules[i].getState();
        }
        logger().debug("EstimatedPosition", getPosition())
                .debug("GyroHeading", gyroYaw.get())
                .debug("CurrentVelocity", getCurrentSpeed())
                .debug("ModulePositions", modulePositions)
                .debug("ModuleVelocities", moduleVelocities);
        field.setRobotPose(getPosition());
    }

    public static class SwerveConstraints {
        private final AngularAcceleration maxAngularAccel;
        private final AngularVelocity maxAngularVelocity;
        private final LinearAcceleration maxLinearAccel;
        private final LinearVelocity maxLinearVelocity;

        public SwerveConstraints(
                AngularVelocity swerveMaxAngularVelocity,
                AngularAcceleration swerveMaxAngularAccel,
                LinearVelocity swerveMaxLinearVelocity,
                LinearAcceleration swerveMaxLinearAccel) {
            this.maxAngularAccel = swerveMaxAngularAccel;
            this.maxAngularVelocity = swerveMaxAngularVelocity;
            this.maxLinearAccel = swerveMaxLinearAccel;
            this.maxLinearVelocity = swerveMaxLinearVelocity;
        }

        public AngularAcceleration getMaxAngularAccel() {
            return maxAngularAccel;
        }

        public AngularVelocity getMaxAngularVelocity() {
            return maxAngularVelocity;
        }

        public LinearAcceleration getMaxLinerAccel() {
            return maxLinearAccel;
        }

        public LinearVelocity getMaxLinearVelocity() {
            return maxLinearVelocity;
        }
    }

    public void neutralOutput() {
        for (SwerveModule module : modules) {
            module.neutralOutput();
        }
    }
}
