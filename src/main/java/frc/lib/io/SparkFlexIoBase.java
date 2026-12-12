package frc.lib.io;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

import frc.lib.core.LoggableIo;

public class SparkFlexIoBase extends LoggableIo<SparkFlexIoBase.SparkFlexIoInputs> {
    private static final String ACTIVE = "Active";

    @AutoLog
    public static abstract class SparkFlexIoInputs implements LoggableInputs {
        public double motorCurrent;
        public double motorTemp;
        public AngularVelocity currentVelocity = RPM.zero();
        public Angle position = Angle.ofRelativeUnits(0, Units.Rotations);
        public double appliedOutput = 0.0;
    }

    public SparkFlexIoBase() {
        super(new SparkFlexIoInputsAutoLogged());
    }

    public void neutralOutput() {
        // neutralOutput() Does not do anything in Replay Mode
        logger().debug(ACTIVE, false);
    }

    public void setVelocity(AngularVelocity setpoint) {
        logger().debug("VelocitySetpoint", setpoint)
                .debug(ACTIVE, true);
    }

    public AngularVelocity getCurrentVelocity() {
        return getInputs().currentVelocity;
    }

    public Angle getAngle() {
        return getInputs().position;
    }

    public void setVoltage(Voltage voltage) {
        logger().debug("Voltage", voltage.in(Volts))
                .debug(ACTIVE, true);
    }

    public void setAngle(Angle setpoint) {
        logger().debug("AngleSetpoint", setpoint)
                .debug(ACTIVE, true);
    }

    public void setPercievedAngle(Angle angle) {
        // Doesn't do anything in Replay Mode
    }
}
