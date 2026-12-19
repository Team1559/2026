package frc.robot.subsystems;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Voltage;

import frc.lib.core.LoggableGroup;
import frc.lib.io.CanCoderIoBase;
import frc.lib.io.CanCoderIoReal;
import frc.lib.io.Pigeon2IoBase;
import frc.lib.io.Pigeon2IoReal;
import frc.lib.io.TalonFXIoBase;
import frc.lib.io.TalonFXIoReal;
import frc.lib.subsystem.swerve.DriveSteerSwerveModule;
import frc.lib.subsystem.swerve.SdsSwerveModuleType;
import frc.lib.subsystem.swerve.SwerveDrive;
import frc.lib.subsystem.swerve.SwerveModule;
import frc.lib.transformer.Channel;
import frc.lib.transformer.Input;
import frc.lib.transformer.Output;
import frc.lib.transformer.util.Rotation2dOffsetter;
import frc.lib.transformer.util.WheelAdapter;
import frc.lib.util.CanRefreshRate;

public class SwerveDrive2026Competition extends SwerveDrive {
    private static final CANBus CANIVORE_BUS = new CANBus("1559_Canivore");
    private static final Mass MASS = Pounds.of(104);
    private static final Distance RADIUS = Inches.of(27 / 2.0);
    private static final MomentOfInertia MOI =
            KilogramSquareMeters.of(MASS.in(Kilograms) * RADIUS.in(Meters) * RADIUS.in(Meters));

    private static final LinearVelocity SWERVE_MAX_LINEAR_VELOCITY = MetersPerSecond.of(5);
    private static final LinearAcceleration SWERVE_MAX_LINEAR_ACCEL =
            SWERVE_MAX_LINEAR_VELOCITY.div(Seconds.of(1));
    private static final AngularVelocity SWERVE_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(2);
    private static final AngularAcceleration SWERVE_MAX_ANGULAR_ACCEL =
            SWERVE_MAX_ANGULAR_VELOCITY.div(Seconds.of(.5));

    private static final AngularVelocity KRAKEN_MAX_FREE_VELOCITY = RPM.of(6000.0);
    private static final Voltage BATTERY_VOLTAGE = Volts.of(12.0);
    private static final Current DRIVE_MOTOR_STATOR_CURRENT = Amps.of(60.0);
    private static final Current DRIVE_MOTOR_SUPPLY_CURRENT = Amps.of(40.0);
    private static final double COEFFICENT_OF_FRICTION = 0.5;

    private static final SdsSwerveModuleType MODULE_TYPE = SdsSwerveModuleType.MK5_R2;

    public static final SwerveConstraints SWERVE_CONSTRAINTS =
            new SwerveConstraints(
                    SWERVE_MAX_ANGULAR_VELOCITY,
                    SWERVE_MAX_ANGULAR_ACCEL,
                    SWERVE_MAX_LINEAR_VELOCITY,
                    SWERVE_MAX_LINEAR_ACCEL);
    public static final SwerveConstraints SLOW_SWERVE_CONSTRAINTS =
            new SwerveConstraints(
                    SWERVE_MAX_ANGULAR_VELOCITY.div(6.0),
                    SWERVE_MAX_ANGULAR_ACCEL,
                    SWERVE_MAX_LINEAR_VELOCITY.div(6),
                    SWERVE_MAX_LINEAR_ACCEL);

    private static final double swerveModuleX = Units.inchesToMeters(10.875);
    private static final double swerveModuleY = Units.inchesToMeters(10.875);
    private static final SwerveModuleConfig[] MODULE_CONFIGS = {
        new SwerveModuleConfig(
                "FrontLeft",
                1,
                3,
                2,
                Rotation2d.fromRadians(1.866855),
                new Translation2d(swerveModuleX, swerveModuleY)),
        new SwerveModuleConfig(
                "FrontRight",
                4,
                6,
                5,
                Rotation2d.fromRadians(1.825437),
                new Translation2d(swerveModuleX, -swerveModuleY)),
        new SwerveModuleConfig(
                "BackLeft",
                10,
                12,
                11,
                Rotation2d.fromRadians(-0.248505),
                new Translation2d(-swerveModuleX, swerveModuleY)),
        new SwerveModuleConfig(
                "BackRight",
                7,
                9,
                8,
                Rotation2d.fromRadians(-0.509282),
                new Translation2d(-swerveModuleX, -swerveModuleY))
    };

    public SwerveDrive2026Competition() {
        List<SwerveModule> modules = new ArrayList<>();
        List<Translation2d> locations = new ArrayList<>();
        Pigeon2IoBase gyro = createGyro();

        LoggableGroup moduleGroup = new LoggableGroup();
        for (SwerveModuleConfig config : MODULE_CONFIGS) {
            TalonFXIoBase steerMotor = createSteerMotor(0, 0);
            TalonFXIoBase driveMotor = createDriveMotor(0);
            CanCoderIoBase steerEncoder = createSteerEncoder(0, null);
            modules.add(createSwerveModule(steerMotor, steerEncoder, driveMotor, null, null));
            moduleGroup.addChild(
                    config.name,
                    new LoggableGroup()
                            .addChild("SteerMotor", steerMotor)
                            .addChild("DriveMotor", driveMotor)
                            .addChild("SteerEncoder", steerEncoder));
            locations.add(config.locationOffset);
        }
        Input<Rotation2d> gyroYaw = gyro::getYaw;
        super("SwerveDrive", gyroYaw, modules.toArray(SwerveModule[]::new));
        addChild("Modules", moduleGroup);

        ModuleConfig moduleConfig =
                new ModuleConfig(
                        SdsSwerveModuleType.WHEEL_RADIUS.in(Meters),
                        SWERVE_MAX_LINEAR_VELOCITY.in(MetersPerSecond),
                        COEFFICENT_OF_FRICTION,
                        DCMotor.getKrakenX60(1).withReduction(Math.abs(MODULE_TYPE.driveRatio)),
                        DRIVE_MOTOR_STATOR_CURRENT.in(Amps),
                        1);

        RobotConfig config =
                new RobotConfig(MASS, MOI, moduleConfig, locations.toArray(Translation2d[]::new));
        configureAuto(config);
    }

    @Override
    public void periodic() {
        super.periodic();
        logger().debug("CAN Utilization", CANIVORE_BUS.getStatus().BusUtilization);
    }

    private static TalonFXIoBase createDriveMotor(int driveMotorId) {
        if (Logger.hasReplaySource()) {
            return new TalonFXIoBase();
        }
        TalonFX driveMotorTalonFX = new TalonFX(driveMotorId, CANIVORE_BUS);
        TalonFXConfiguration driveMotorConfig = new TalonFXConfiguration();

        driveMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveMotorConfig.MotorOutput.Inverted = MODULE_TYPE.driveDirection;
        driveMotorConfig.Slot0.kV =
                BATTERY_VOLTAGE.in(Volts) / KRAKEN_MAX_FREE_VELOCITY.in(RotationsPerSecond);
        driveMotorConfig.CurrentLimits.StatorCurrentLimit = DRIVE_MOTOR_STATOR_CURRENT.in(Amps);
        driveMotorConfig.CurrentLimits.SupplyCurrentLimit = DRIVE_MOTOR_SUPPLY_CURRENT.in(Amps);

        driveMotorTalonFX.setPosition(0);

        driveMotorTalonFX.getVelocity().setUpdateFrequency(CanRefreshRate.DEFAULT.rateHz);
        driveMotorTalonFX.getPosition().setUpdateFrequency(CanRefreshRate.FAST.rateHz);
        driveMotorTalonFX.getDeviceTemp().setUpdateFrequency(CanRefreshRate.SLOW.rateHz);
        driveMotorTalonFX.getStatorCurrent().setUpdateFrequency(CanRefreshRate.DEFAULT.rateHz);
        return new TalonFXIoReal(driveMotorTalonFX, driveMotorConfig);
    }

    private static TalonFXIoBase createSteerMotor(int steerMotorId, int canCoderId) {
        if (Logger.hasReplaySource()) {
            return new TalonFXIoBase();
        }
        TalonFX steerMotorTalonFX = new TalonFX(steerMotorId, CANIVORE_BUS);

        TalonFXConfiguration steerMotorConfig = new TalonFXConfiguration();
        steerMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        steerMotorConfig.MotorOutput.Inverted = MODULE_TYPE.steerDirection;

        // Apply PID Config
        steerMotorConfig.Slot0.kP = 80;
        steerMotorConfig.Feedback.FeedbackRemoteSensorID = canCoderId;
        steerMotorConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        steerMotorConfig.ClosedLoopGeneral.ContinuousWrap = true;
        steerMotorTalonFX.getDeviceTemp().setUpdateFrequency(CanRefreshRate.SLOW.rateHz);
        steerMotorTalonFX.getStatorCurrent().setUpdateFrequency(CanRefreshRate.DEFAULT.rateHz);

        return new TalonFXIoReal(steerMotorTalonFX, steerMotorConfig);
    }

    private static CanCoderIoBase createSteerEncoder(int canCoderId, Rotation2d canCoderOffset) {
        if (Logger.hasReplaySource()) {
            return new CanCoderIoBase();
        }
        CANcoder canCoder = new CANcoder(canCoderId, CANIVORE_BUS);

        canCoder.getAbsolutePosition().setUpdateFrequency(CanRefreshRate.FAST.rateHz);
        return new CanCoderIoReal(canCoder, new CANcoderConfiguration());
    }

    private static DriveSteerSwerveModule createSwerveModule(
            TalonFXIoBase steerMotor,
            CanCoderIoBase encoder,
            TalonFXIoBase driveMotor,
            Rotation2d canCoderOffset,
            Translation2d locationOffset) {
        Channel<Rotation2d> steerAngle =
                Channel.from(
                                encoder::getAngle,
                                Output.from(steerMotor::setAngle).transform(Rotation2d::getMeasure))
                        .transform(new Rotation2dOffsetter(canCoderOffset));
        WheelAdapter adapter =
                new WheelAdapter(SdsSwerveModuleType.WHEEL_RADIUS, MODULE_TYPE.driveRatio);
        Channel<LinearVelocity> driveVelocity =
                Channel.from(driveMotor::getCurrentVelocity, driveMotor::setVelocity)
                        .transform(adapter.velocityTransformer());
        Input<Distance> driveDistance =
                Input.from(driveMotor::getAngle).transform(adapter.positionTransformer());
        Runnable neutralSteering = steerMotor::neutralOutput;
        Runnable neutralDriving = driveMotor::neutralOutput;
        return new DriveSteerSwerveModule(
                locationOffset,
                steerAngle,
                driveVelocity,
                driveDistance,
                neutralSteering,
                neutralDriving);
    }

    private static Pigeon2IoBase createGyro() {
        return new Pigeon2IoReal(new Pigeon2(13, CANIVORE_BUS));
    }

    public record SwerveModuleConfig(
            String name,
            int steerMotorId,
            int driveMotorId,
            int encoderId,
            Rotation2d encoderOffset,
            Translation2d locationOffset) {}
}
