package frc.lib.io;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

import frc.lib.core.LoggableIo;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class TalonFXIoBase extends LoggableIo<TalonFXIoBase.TalonFXIoInputs> {
    private static final String ACTIVE = "Active";

    @AutoLog
    public static abstract class TalonFXIoInputs implements LoggableInputs {
        public Current statorCurrent;
        public Current supplyCurrent;
        public Temperature motorTemp;
        public AngularVelocity currentVelocity = RPM.zero();
        public Angle position = Angle.ofRelativeUnits(0, Units.Rotations);
    }

    public TalonFXIoBase() {
        super(new TalonFXIoInputsAutoLogged());
    }

    public void neutralOutput() {
        logger().debug(ACTIVE, false);
    }

    public Angle getAngle() {
        return getInputs().position;
    }

    public void setVoltage(Voltage voltage) {
        logger().debug("Voltage", voltage.in(Volts))
                .debug(ACTIVE, true);
    }

    public void setAngle(Angle angle) {
        logger().debug("AngleSetpoint", angle)
                .debug(ACTIVE, true);
    }

    public void setPercievedAngle(Angle angle) {
        // Doesn't do anything in Replay Mode
    }

    public void setVelocity(AngularVelocity setpoint) {
        logger().debug("VelocitySetpoint", setpoint)
                .debug(ACTIVE, true);
    }

    public AngularVelocity getCurrentVelocity() {
        return getInputs().currentVelocity;
    }
}
