package frc.robot.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.FeetPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;

import java.util.function.Supplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.pathplanner.lib.util.FlippingUtil;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.util.container.CircularBuffer;

import frc.lib.core.LoggableGroup;
import frc.lib.core.LoggableSubsystem;
import frc.lib.io.CanCoderIoBase;
import frc.lib.io.CanCoderIoReal;
import frc.lib.io.SparkFlexIoBase;
import frc.lib.io.SparkFlexIoReal;
import frc.lib.transformer.Channel;
import frc.lib.transformer.Input;
import frc.lib.transformer.Output;
import frc.lib.transformer.util.Rotation2dOffsetter;
import frc.lib.transformer.util.UnitRatio;
import frc.lib.util.ChineseRemainderAngle;
import frc.lib.util.ForwardReverseNeutral;

public class Shooter2026 extends LoggableSubsystem {
    private final Supplier<Pose2d> robotPositionSupplier;
    private final Supplier<ChassisVelocities> robotSpeedSupplier;

    private AngularVelocity targetFlywheelVelocity = RPM.zero();
    // ^ Init at zero to fix crash due to null in isFlywheelReady
    private Translation3d targetFieldSpace;
    private boolean isShooting;
    private double timestampFlywheelNotReady;

    private ForwardReverseNeutral feedwheelState = ForwardReverseNeutral.NEUTRAL;
    private ForwardReverseNeutral flywheelState = ForwardReverseNeutral.NEUTRAL;

    private static final Rotation2d flapperAngle = Rotation2d.fromDegrees(52);

    private final Channel<Angle> turretMotorAngle;
    private final Output<Angle> turretMotorSetpoint;
    private final Input<Angle> turretSensorAngle;
    private final Channel<AngularVelocity> flywheelVelocity;
    private final Runnable flywheelNeutralOutput;
    private final Channel<AngularVelocity> feedwheelVelocity;
    private final Runnable feedwheelNeutralOutput;

    private static final Pose3d TURRET_OFFSET =
            new Pose3d(Inches.of(5.5), Inches.of(5.5), Inches.of(28), Rotation3d.ZERO);

    public static final Translation3d BLUE_HUB_LOCATION =
            new Translation3d(4.620, 4.030, Units.feetToMeters(6));
    public static final Translation3d RED_HUB_LOCATION =
            new Translation3d(FlippingUtil.flipFieldPosition(BLUE_HUB_LOCATION.toTranslation2d()))
                    .plus(new Translation3d(0, 0, BLUE_HUB_LOCATION.getZ()));
    public static final Translation3d BLUE_FERRY_ONE =
            new Translation3d(Meters.of(2.525), Meters.of(6.558), Inches.of(0));
    public static final Translation3d BLUE_FERRY_TWO =
            new Translation3d(Meters.of(2.492), Meters.of(1.523), Inches.of(0));

    public static final LinearAcceleration GRAVITATIONAL_ACCEL =
            MetersPerSecondPerSecond.of(9.80665);
    private static final Time FLYWHEEL_DEBOUNCE = Seconds.of(0.15);
    private static final AngularVelocity TOLERANCE = RPM.of(100);
    // private static final Time LOOKAHEAD = Seconds.of(1 / 20d);

    private static final Angle TURRET_MAX = Degrees.of(200);
    private static final Angle TURRET_MIN = Degrees.of(-60);
    private static final Angle TURRET_MID = TURRET_MAX.plus(TURRET_MIN).div(2);

    private static boolean lockToZero = false;

    private static final int PREVIOUS_MEASUREMENT_COUNT = 5;
    private final CircularBuffer<PastAngle> previousAngles =
            new CircularBuffer<>(PREVIOUS_MEASUREMENT_COUNT);

    private record PastAngle(Double timestamp, Rotation2d angle) {}

    public Shooter2026(
            Supplier<Pose2d> robotPositionSupplier,
            Supplier<ChassisVelocities> robotSpeedSupplier) {
        SparkFlexIoBase turretMotor = makeTurret();
        SparkFlexIoBase flywheelMotor = makeFlywheel();
        SparkFlexIoBase feedwheelMotor = makeFeedwheel();
        CanCoderIoBase turretEncoderOne =
                makeCanCoder(14, SensorDirectionValue.CounterClockwise_Positive);
        CanCoderIoBase turretEncoderTwo = makeCanCoder(15, SensorDirectionValue.Clockwise_Positive);
        ChineseRemainderAngle crtSensor =
                new ChineseRemainderAngle(
                        21,
                        20,
                        200,
                        Input.from(turretEncoderOne::getAngle)
                                .transform(new Rotation2dOffsetter(Degrees.of(108.544922))),
                        Input.from(turretEncoderTwo::getAngle)
                                .transform(new Rotation2dOffsetter(Degrees.of(6.943359))),
                        Degrees.of(-240),
                        Degrees.of(240));

        UnitRatio<AngleUnit, Angle> turretGearRatio = new UnitRatio<>(10d);
        turretMotorAngle =
                Channel.from(turretMotor::getAngle, turretMotor::setPercievedAngle)
                        .transform(turretGearRatio);
        turretMotorSetpoint = Output.from(turretMotor::setAngle).transform(turretGearRatio);
        turretSensorAngle = crtSensor::getAngle;
        flywheelVelocity =
                Channel.from(flywheelMotor::getCurrentVelocity, flywheelMotor::setVelocity);
        flywheelNeutralOutput = flywheelMotor::neutralOutput;
        feedwheelVelocity =
                Channel.from(feedwheelMotor::getCurrentVelocity, feedwheelMotor::setVelocity);
        feedwheelNeutralOutput = feedwheelMotor::neutralOutput;

        super("Shooter");
        this.robotPositionSupplier = robotPositionSupplier;
        this.robotSpeedSupplier = robotSpeedSupplier;
        this.addChild("Turret", turretMotor);
        this.addChild("Flywheel", flywheelMotor);
        this.addChild("FeedWheel", feedwheelMotor);
        this.addChild(
                "TurretAngleSensor",
                new LoggableGroup()
                        .addChild("CanCoderOne", turretEncoderOne)
                        .addChild("CanCoderTwo", turretEncoderTwo));
        zeroTurret();
    }

    private static SparkFlexIoBase makeFlywheel() {
        if (Logger.hasReplaySource()) {
            return new SparkFlexIoBase();
        } else {
            SparkFlexConfig config = new SparkFlexConfig();
            config.closedLoop.pid(0.0005, 0, 0.05);
            config.closedLoop.feedForward.kV(0.000151 * 12);
            config.inverted(false);
            config.idleMode(IdleMode.kCoast);
            config.voltageCompensation(12.0);
            return new SparkFlexIoReal(
                    new SparkFlex(CANPort.CAN_S0, 17, MotorType.kBrushless), config);
        }
    }

    private static SparkFlexIoBase makeFeedwheel() {
        if (Logger.hasReplaySource()) {
            return new SparkFlexIoBase();
        }
        SparkFlexConfig config = new SparkFlexConfig();
        config.closedLoop.pid(0, 0, 0);
        config.closedLoop.feedForward.kV(0.00016 * 12);
        config.idleMode(IdleMode.kBrake);
        config.voltageCompensation(12.0);
        return new SparkFlexIoReal(new SparkFlex(CANPort.CAN_S0, 16, MotorType.kBrushless), config);
    }

    private static SparkFlexIoBase makeTurret() {
        if (Logger.hasReplaySource()) {
            return new SparkFlexIoBase();
        }
        SparkFlexConfig config = new SparkFlexConfig();
        config.closedLoop.maxOutput(.15);
        config.closedLoop.minOutput(-.15);
        config.closedLoop.pid(0.8, 0.0005, 0);
        config.closedLoop.iZone(0.2);
        config.closedLoop.allowedClosedLoopError(
                Degrees.of(0.1 * 10).in(Rotations), ClosedLoopSlot.kSlot0); // 0.24
        config.voltageCompensation(12.0);
        config.inverted(true);
        config.idleMode(IdleMode.kBrake);
        return new SparkFlexIoReal(new SparkFlex(CANPort.CAN_S0, 19, MotorType.kBrushless), config);
    }

    public Angle getAngle() {
        return turretMotorAngle.get();
    }

    private static CanCoderIoBase makeCanCoder(int id, SensorDirectionValue directionValue) {
        if (Logger.hasReplaySource()) {
            return new CanCoderIoBase();
        }
        CANcoderConfiguration config = new CANcoderConfiguration();
        config.MagnetSensor.SensorDirection = directionValue;
        return new CanCoderIoReal(new CANcoder(id, new CANBus(CANPort.CAN_S0)), config);
    }

    public void setTargetFieldSpace(Translation3d target) {
        this.targetFieldSpace = target;
        previousAngles.clear();
    }

    public void setSpinFlywheel(boolean spinFlywheel) {
        if (spinFlywheel) {
            flywheelState = ForwardReverseNeutral.FORWARD;
        } else {
            flywheelState = ForwardReverseNeutral.NEUTRAL;
        }
    }

    public void setShooting(boolean shouldShoot) {
        this.isShooting = shouldShoot;
        if (isShooting) {
            feedwheelState = ForwardReverseNeutral.FORWARD;
        } else {
            feedwheelState = ForwardReverseNeutral.NEUTRAL;
        }
    }

    public final void useAbsoluteAngle() {
        Angle crtAngle = turretSensorAngle.get();
        turretMotorAngle.set(crtAngle);
        logger().dashboard("CrtAngle", crtAngle);
    }

    public final void zeroTurret() {
        turretMotorAngle.set(Degrees.of(0));
    }

    public final void ninetyTurret() {
        turretMotorAngle.set(Degrees.of(90));
    }

    public AngularVelocity getTargetFlywheelVelocity() {
        return targetFlywheelVelocity;
    }

    public boolean isFlywheelReady() {

        if (Math.abs(flywheelVelocity.get().minus(targetFlywheelVelocity).in(RPM))
                        < TOLERANCE.in(RPM)
                && targetFlywheelVelocity.gt(RPM.zero())) {
            return Timer.getTimestamp() - timestampFlywheelNotReady > FLYWHEEL_DEBOUNCE.in(Seconds);
        } else if (flywheelVelocity.get().gt(RPM.of(4500))
                && targetFlywheelVelocity.gt(RPM.of(5000))) {
            return true;
        } else {
            timestampFlywheelNotReady = Timer.getTimestamp();
            return false;
        }
    }

    private static Translation3d calculateTargetShooterSpace(
            Translation3d targetFieldSpace, Pose2d robotPosition, Pose3d turretOffset) {
        if (targetFieldSpace == null) {
            return null;
        }
        // Target Position in robot coordinates
        Translation3d robotTranslation = new Translation3d(robotPosition.getTranslation());
        Rotation3d robotRotation = new Rotation3d(robotPosition.getRotation());
        Translation3d robotToTarget =
                targetFieldSpace.minus(robotTranslation).rotateBy(robotRotation.inverse());

        // Target position in turret coordinates
        Translation3d turretTranslation = turretOffset.getTranslation();
        Rotation3d turretRotation = turretOffset.getRotation();

        return robotToTarget.minus(turretTranslation).rotateBy(turretRotation.inverse());
    }

    private static Translation3d shooterSpaceToFieldSpace(
            Translation3d translationShooterSpace, Pose2d robotPosition, Pose3d turretOffset) {
        // Location in robot space
        Translation3d robotSpace =
                translationShooterSpace
                        .rotateBy(turretOffset.getRotation())
                        .plus(turretOffset.getTranslation());
        // Location in field space
        return robotSpace
                .rotateBy(new Rotation3d(robotPosition.getRotation()))
                .plus(new Translation3d(robotPosition.getTranslation()));
    }

    private static LinearVelocity calculateProjectileSpeedFixedAngle(
            Translation2d target, Rotation2d angle) {
        double projectileVelocity =
                Math.sqrt(
                        GRAVITATIONAL_ACCEL.in(MetersPerSecondPerSecond)
                                * (Math.pow(target.getX(), 2))
                                / (2
                                        * Math.pow(angle.getCos(), 2)
                                        * (target.getX() * angle.getTan() - target.getY())));
        if (Double.isFinite(projectileVelocity)) {
            return MetersPerSecond.of(projectileVelocity);
        } else {
            return null;
        }
    }

    private static AngularVelocity calculateFlywheelVelocity(LinearVelocity projectileVelocity) {
        return RPM.of(
                -9.34
                        + 139 * projectileVelocity.in(FeetPerSecond)
                        + 0.276 * Math.pow(projectileVelocity.in(FeetPerSecond), 2));
        // return RPM.of(3000);
    }

    private static Translation3d calculateVirtualTarget(
            Time initialGuess,
            Translation3d initialHubPose,
            Translation3d hubVelocity,
            Rotation2d pitch) {
        Time guess = initialGuess;
        for (int i = 0; i < 10; i++) {
            Distance error = error(guess, initialHubPose, hubVelocity, pitch);
            if (error.lt(Meters.of(0.01))) {
                break;
            }
            LinearVelocity errorDerivative =
                    errorDerivative(guess, initialHubPose, hubVelocity, pitch);
            guess = guess.minus(error.div(errorDerivative));
        }

        return targetAtTimeT(guess, initialHubPose, hubVelocity);
    }

    private static Translation3d targetAtTimeT(
            Time t, Translation3d initialHubPose, Translation3d hubVelocity) {
        return initialHubPose.plus(hubVelocity.times(t.in(Seconds)));
    }

    private static Distance error(
            Time t, Translation3d initialHubPose, Translation3d hubVelocity, Rotation2d pitch) {
        Translation3d hubPoseAtT = targetAtTimeT(t, initialHubPose, hubVelocity);
        return hubPoseAtT
                .getMeasureZ()
                .plus(GRAVITATIONAL_ACCEL.times(t).times(t).times(0.5))
                .minus(Meters.of(pitch.getTan() * hubPoseAtT.toTranslation2d().getNorm()));
    }

    private static LinearVelocity errorDerivative(
            Time t, Translation3d initialHubPose, Translation3d hubVelocity, Rotation2d pitch) {
        Translation3d hubPoseAtT = targetAtTimeT(t, initialHubPose, hubVelocity);
        LinearVelocity bigFreakingFraction =
                MetersPerSecond.of(
                        pitch.getTan()
                                * (((hubVelocity.getX() * hubPoseAtT.getX())
                                                + (hubVelocity.getY() * hubPoseAtT.getY()))
                                        / (hubPoseAtT.toTranslation2d().getNorm())));

        return hubVelocity
                .getMeasureZ()
                .per(Second)
                .plus(GRAVITATIONAL_ACCEL.times(t))
                .minus(bigFreakingFraction);
    }

    @Override
    public void periodic() {
        super.periodic();

        Pose2d robotPosition = robotPositionSupplier.get();
        Translation3d target =
                calculateTargetShooterSpace(targetFieldSpace, robotPosition, TURRET_OFFSET);

        Angle chineseAngle = turretSensorAngle.get();
        logger().debug("TargetFieldSpace", targetFieldSpace)
                .debug("TargetShooterSpace", target)
                .debug("FlywheelState", flywheelState)
                .debug("FeedwheelState", feedwheelState)
                .debug("OutputVelocity", flywheelVelocity.get())
                .debug("TurretAngle", turretMotorAngle.get())
                .debug("IsFlywheelReady?", isFlywheelReady())
                .debug("CrtAngle", chineseAngle)
                .debug("ChineseDifference", chineseAngle.minus(turretMotorAngle.get()));

        if (feedwheelState == ForwardReverseNeutral.FORWARD) {
            feedwheelVelocity.set(RPM.of(1500));
        } else if (feedwheelState == ForwardReverseNeutral.REVERSE) {
            feedwheelVelocity.set(RPM.of(-1000));
        } else {
            feedwheelNeutralOutput.run();
        }

        logger().dashboard("IsShooting", feedwheelState == ForwardReverseNeutral.FORWARD);
        if (target == null) {
            return;
        }
        Rotation2d angleToTarget = calculateAngleToTarget(target);
        Translation2d targetTurretSpace = calculateTargetLocationTurretSpace(target, angleToTarget);
        LinearVelocity projectileVelocity =
                calculateProjectileSpeedFixedAngle(targetTurretSpace, flapperAngle);
        if (projectileVelocity == null) {
            logger().debugPrintln("Projectile velocity is not finite, target is impossible to hit");
            return;
        }
        Time initialGuess =
                targetTurretSpace
                        .getMeasureX()
                        .div(projectileVelocity.times(flapperAngle.getCos()));
        logger().debug("InitialGuess", initialGuess);

        ChassisVelocities robotSpeed = robotSpeedSupplier.get();
        Translation3d targetSpeed =
                new Translation3d(robotSpeed.vx, robotSpeed.vy, 0)
                        .unaryMinus()
                        .rotateBy(TURRET_OFFSET.getRotation().inverse());
        logger().debug("TargetSpeed", targetSpeed);

        Translation3d virtualTarget =
                calculateVirtualTarget(initialGuess, target, targetSpeed, flapperAngle);
        logger().debug("VirtualTarget", virtualTarget)
                .debug(
                        "VirtualTargetFieldSpace",
                        shooterSpaceToFieldSpace(virtualTarget, robotPosition, TURRET_OFFSET));

        angleToTarget = calculateAngleToTarget(virtualTarget);
        Angle turretSetpoint = angleToTarget.getMeasure();
        while (turretSetpoint.lt(TURRET_MID.minus(Degrees.of(180)))) {
            turretSetpoint = turretSetpoint.plus(Rotations.one());
        }
        while (turretSetpoint.gt(TURRET_MID.plus(Degrees.of(180)))) {
            turretSetpoint = turretSetpoint.minus(Rotations.one());
        }
        Angle angleToTargetInRange = turretSetpoint;
        // if (previousAngles.size() > 0) {
        // PastAngle pastAngle = previousAngles.getLast();
        // AngularVelocity velocityOfTarget =
        // angleToTarget.minus(pastAngle.angle).getMeasure()
        // .div(Seconds.of(Timer.getTimestamp() - pastAngle.timestamp));
        // logger().debug("VelocityOfTarget", velocityOfTarget);
        // turretSetpoint = turretSetpoint.plus(velocityOfTarget.times(LOOKAHEAD));
        // }

        logger().debug("AngleToTarget", angleToTarget).debug("TurretSetpoint", turretSetpoint);

        if (lockToZero) {
            turretMotorSetpoint.set(Degrees.of(0));
        } else {
            turretMotorSetpoint.set(turretSetpoint);
        }

        targetTurretSpace = calculateTargetLocationTurretSpace(virtualTarget, angleToTarget);
        logger().debug("VirtualTargetTurretSpace", targetTurretSpace);
        projectileVelocity = calculateProjectileSpeedFixedAngle(targetTurretSpace, flapperAngle);
        if (projectileVelocity == null) {
            logger().debugPrintln("Projectile velocity is not finite, target is impossible to hit");
            return;
        }
        logger().debug("ProjectileVelocitySetpoint", projectileVelocity);

        if (flywheelState == ForwardReverseNeutral.FORWARD
                && Double.isFinite(projectileVelocity.in(MetersPerSecond))) {
            targetFlywheelVelocity = calculateFlywheelVelocity(projectileVelocity);
            logger().debug("TargetFlywheelVelocity", targetFlywheelVelocity);
            flywheelVelocity.set(targetFlywheelVelocity);
        } else if (flywheelState == ForwardReverseNeutral.REVERSE) {
            flywheelVelocity.set(RPM.of(-1000));
        } else {
            logger().debug("TargetFlywheelVelocity", RPM.zero());
            flywheelNeutralOutput.run();
        }

        Angle turretError = turretMotorAngle.get().minus(angleToTargetInRange);
        logger().dashboard(
                        "TurretOK",
                        angleToTargetInRange.gt(TURRET_MIN)
                                && angleToTargetInRange.lt(TURRET_MAX)
                                && turretError.abs(Degrees) < 5)
                .debug("TurretError", turretError);

        previousAngles.addFirst(new PastAngle(Timer.getTimestamp(), angleToTarget));
    }

    public void setTurretAngle(Angle setAngle) {
        turretMotorSetpoint.set(setAngle);
        logger().debug("TargetTurretAngle", setAngle);
    }

    private static Rotation2d calculateAngleToTarget(Translation3d targetShooterSpace) {
        return new Rotation2d(targetShooterSpace.getX(), targetShooterSpace.getY());
    }

    private static Translation2d calculateTargetLocationTurretSpace(
            Translation3d target3d, Rotation2d turretAngle) {
        Translation3d targetOnPlane = target3d.rotateBy(new Rotation3d(turretAngle.unaryMinus()));
        if (Math.abs(targetOnPlane.getY()) >= 1E-6) {
            System.out.println(
                    "TargetOnPlane has a Y value of " + targetOnPlane.getY() + ", should be 0");
        }
        return new Translation2d(
                targetOnPlane.getX(), targetOnPlane.getZ()); // Z is up, is referred to as Y in 2d
    }

    public Command getAimCommand(Supplier<Translation3d> target) {
        return new InstantCommand(() -> setTargetFieldSpace(target.get()));
    }

    public static Translation3d ourHubLocation() {
        return MatchState.getAlliance().orElse(Alliance.RED) == Alliance.RED
                ? RED_HUB_LOCATION
                : BLUE_HUB_LOCATION;
    }

    public Translation3d targetLocation() {
        Alliance alliance = MatchState.getAlliance().orElse(Alliance.RED);
        Translation3d target;
        Pose2d robotLocation = robotPositionSupplier.get();
        if (alliance == Alliance.RED) {
            robotLocation = FlippingUtil.flipFieldPose(robotLocation);
        }
        if (robotLocation.getMeasureX().lt(Inches.of(182.11))) {
            target = BLUE_HUB_LOCATION;
        } else if (robotLocation.getMeasureY().gt(Inches.of(158.84))) {
            target = BLUE_FERRY_ONE;
        } else {
            target = BLUE_FERRY_TWO;
        }

        if (alliance == Alliance.RED) {
            return flip(target);
        }
        return target;
    }

    public static Translation3d flip(Translation3d t) {
        Translation2d flipped2d = FlippingUtil.flipFieldPosition(t.toTranslation2d());
        return new Translation3d(flipped2d.getX(), flipped2d.getY(), t.getZ());
    }

    public boolean isShooting() {
        return isShooting;
    }

    public void neutralAll() {
        flywheelState = ForwardReverseNeutral.NEUTRAL;
        feedwheelState = ForwardReverseNeutral.NEUTRAL;
    }

    public void reverseFeedwheel() {
        feedwheelState = ForwardReverseNeutral.REVERSE;
    }

    public void neutralFeedwheel() {
        feedwheelState = ForwardReverseNeutral.NEUTRAL;
    }

    public void reverseAll() {
        flywheelState = ForwardReverseNeutral.REVERSE;
        feedwheelState = ForwardReverseNeutral.REVERSE;
    }

    public void lockTurretToZero() {
        lockToZero = true;
    }

    public void unlockTurret() {
        lockToZero = false;
    }
}
