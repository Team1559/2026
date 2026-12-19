package frc.robot.subsystems;

import static org.wpilib.units.Units.Volts;

import java.util.function.BooleanSupplier;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Voltage;

import frc.lib.core.LoggableSubsystem;
import frc.lib.io.SparkFlexIoBase;
import frc.lib.io.SparkFlexIoReal;
import frc.lib.transformer.Output;
import frc.lib.util.ForwardReverseNeutral;

public class Indexer2026 extends LoggableSubsystem {
    private static final int MOTOR_ID = 26;
    private static final Voltage FORWARDS_VOLTAGE = Volts.of(9);
    private static final Voltage REVERSE_VOLTAGE = Volts.of(-6);

    private ForwardReverseNeutral commandedState = ForwardReverseNeutral.FORWARD;

    private final BooleanSupplier[] runConditions;

    private final Output<Voltage> motorVoltage;
    private final Runnable motorNeutralOutput;

    public Indexer2026(BooleanSupplier... runConditions) {
        super("Indexer");
        SparkFlexIoBase motor = makeIndexerMotor();
        addChild("IndexerMotor", motor);
        this.runConditions = runConditions;

        motorVoltage = motor::setVoltage;
        motorNeutralOutput = motor::neutralOutput;
    }

    private static SparkFlexIoBase makeIndexerMotor() {
        if (Logger.hasReplaySource()) {
            return new SparkFlexIoBase();
        }
        SparkFlexConfig config = new SparkFlexConfig();
        config.idleMode(IdleMode.kBrake);
        config.inverted(false);
        config.smartCurrentLimit(80);
        return new SparkFlexIoReal(
                new SparkFlex(CANPort.CAN_S0, MOTOR_ID, MotorType.kBrushless), config);
    }

    public void runForwards() {
        commandedState = ForwardReverseNeutral.FORWARD;
    }

    public void runReverse() {
        commandedState = ForwardReverseNeutral.REVERSE;
    }

    public void stop() {
        commandedState = ForwardReverseNeutral.NEUTRAL;
    }

    @Override
    public void periodic() {
        super.periodic();
        if (commandedState == ForwardReverseNeutral.FORWARD) {
            motorVoltage.set(FORWARDS_VOLTAGE);
        } else if (commandedState == ForwardReverseNeutral.REVERSE) {
            motorVoltage.set(REVERSE_VOLTAGE);
        } else {
            boolean run = false;
            for (BooleanSupplier shouldRun : runConditions) {
                if (shouldRun.getAsBoolean()) {
                    run = true;
                    break;
                }
            }
            if (run) {
                motorVoltage.set(FORWARDS_VOLTAGE);
            } else {
                motorNeutralOutput.run();
            }
        }
    }
}
