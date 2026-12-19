package frc.robot.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

import frc.lib.core.LoggableSubsystem;
import frc.lib.io.CanCoderIoBase;
import frc.lib.io.CanCoderIoReal;
import frc.lib.io.SparkFlexIoBase;
import frc.lib.io.SparkFlexIoReal;
import frc.lib.transformer.Input;
import frc.lib.transformer.Output;
import frc.lib.transformer.util.Rotation2dOffsetter;
import frc.lib.util.ForwardReverseNeutral;

public class Intake2026 extends LoggableSubsystem {
    private static final int INTAKE_MOTOR_ID = 22;
    private static final int ELBOW_MOTOR_ID = 21;
    private static final int ELBOW_ENCODER_ID = 16;
    private static final Voltage FORWARD_VOLTAGE = Volts.of(4);
    private static final Voltage REVERSE_VOLTAGE = Volts.of(-5);
    private static final Voltage ELBOW_UP_VOLTAGE = Volts.of(3);
    private static final Voltage ELBOW_DOWN_VOLTAGE = Volts.of(-2);
    private static final Voltage HOLD_ELBOW_UP = Volts.of(0.5);
    private static final Voltage HOLD_ELBOW_DOWN = Volts.of(-0.4);
    private static final Angle ELBOW_OFFSET = Degrees.of(-235.810547);
    private static final Angle UP_ANGLE = Degrees.of(86);
    private static final Angle DOWN_ANGLE = Degrees.of(30);

    private final Output<Voltage> intakeMotorVoltage;
    private final Runnable intakeMotorNeutralOutput;
    private final Output<Voltage> elbowMotorVoltage;
    private final Runnable elbowMotorNeutralOutput;
    private final Input<Angle> elbowEncoderAngle;

    private ElbowState elbowState = ElbowState.NEUTRAL;
    private ForwardReverseNeutral intakeState = ForwardReverseNeutral.NEUTRAL;

    public Intake2026() {
        SparkFlexIoBase intakeMotor = makeIntakeMotor();
        SparkFlexIoBase elbowMotor = makeElbowMotor();
        CanCoderIoBase elbowEncoder = makeElbowEncoder();

        intakeMotorVoltage = intakeMotor::setVoltage;
        intakeMotorNeutralOutput = intakeMotor::neutralOutput;
        elbowMotorVoltage = elbowMotor::setVoltage;
        elbowMotorNeutralOutput = elbowMotor::neutralOutput;
        elbowEncoderAngle =
                Input.from(elbowEncoder::getAngle)
                        .transform(new Rotation2dOffsetter(ELBOW_OFFSET))
                        .transform(Rotation2d::getMeasure);

        super("Intake");

        addChild("IntakeMotor", intakeMotor);
        addChild("ElbowMotor", elbowMotor);
        addChild("ElbowEncoder", elbowEncoder);
    }

    private static SparkFlexIoBase makeIntakeMotor() {
        if (Logger.hasReplaySource()) {
            return new SparkFlexIoBase();
        }
        SparkFlexConfig config = new SparkFlexConfig();
        config.idleMode(IdleMode.kBrake);
        config.inverted(false);
        config.smartCurrentLimit(80);
        return new SparkFlexIoReal(
                new SparkFlex(CANPort.CAN_S0, INTAKE_MOTOR_ID, MotorType.kBrushless), config);
    }

    private static SparkFlexIoBase makeElbowMotor() {
        if (Logger.hasReplaySource()) {
            return new SparkFlexIoBase();
        }
        SparkFlexConfig config = new SparkFlexConfig();
        config.idleMode(IdleMode.kBrake);
        config.smartCurrentLimit(80);
        return new SparkFlexIoReal(
                new SparkFlex(CANPort.CAN_S0, ELBOW_MOTOR_ID, MotorType.kBrushless), config);
    }

    private static CanCoderIoBase makeElbowEncoder() {
        if (Logger.hasReplaySource()) {
            return new CanCoderIoBase();
        }
        CANcoderConfiguration config = new CANcoderConfiguration();
        config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.10;
        return new CanCoderIoReal(
                new CANcoder(ELBOW_ENCODER_ID, new CANBus(CANPort.CAN_S0)), config);
    }

    public void moveElbowUp() {
        elbowState = ElbowState.UP;
    }

    public void moveElbowDown() {
        elbowState = ElbowState.DOWN;
    }

    public void elbowNeutral() {
        elbowState = ElbowState.NEUTRAL;
    }

    public void runForwards() {
        intakeState = ForwardReverseNeutral.FORWARD;
    }

    public void runReverse() {
        intakeState = ForwardReverseNeutral.REVERSE;
    }

    public void stop() {
        intakeState = ForwardReverseNeutral.NEUTRAL;
    }

    @Override
    public void periodic() {
        super.periodic();
        logger().debug("ElbowUp", isAtUpperLimit())
                .debug("ElbowDown", isAtLowerLimit())
                .debug("ElbowState", elbowState)
                .debug("ElbowAngle", elbowEncoderAngle.get());
        switch (elbowState) {
            case NEUTRAL:
                elbowMotorNeutralOutput.run();
                break;
            case UP:
                if (isAtUpperLimit()) {
                    elbowMotorVoltage.set(HOLD_ELBOW_UP);
                } else {
                    elbowMotorVoltage.set(ELBOW_UP_VOLTAGE);
                }
                break;
            case DOWN:
                if (isAtLowerLimit()) {
                    elbowMotorVoltage.set(HOLD_ELBOW_DOWN);
                } else {
                    elbowMotorVoltage.set(ELBOW_DOWN_VOLTAGE);
                }
                break;
        }

        switch (intakeState) {
            case NEUTRAL:
                intakeMotorNeutralOutput.run();
                break;
            case FORWARD:
                if (isAtLowerLimit()) {
                    intakeMotorVoltage.set(FORWARD_VOLTAGE);
                } else {
                    intakeMotorNeutralOutput.run();
                }
                break;
            case REVERSE:
                if (isAtLowerLimit()) {
                    intakeMotorVoltage.set(REVERSE_VOLTAGE);
                } else {
                    intakeMotorNeutralOutput.run();
                }
                break;
        }
    }

    public boolean isAtUpperLimit() {
        return elbowEncoderAngle.get().gte(UP_ANGLE);
    }

    public boolean isAtLowerLimit() {
        return elbowEncoderAngle.get().lte(DOWN_ANGLE);
    }

    public boolean isIntaking() {
        return intakeState == ForwardReverseNeutral.FORWARD;
    }

    private enum ElbowState {
        UP,
        DOWN,
        NEUTRAL
    }
}
