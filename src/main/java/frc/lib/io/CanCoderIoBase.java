package frc.lib.io;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.math.geometry.Rotation2d;

import frc.lib.core.LoggableIo;

public class CanCoderIoBase extends LoggableIo<CanCoderIoBase.CanCoderIoInputs> {
    @AutoLog
    public static abstract class CanCoderIoInputs implements LoggableInputs {
        public Rotation2d rawAngle = Rotation2d.ZERO;
    }

    public CanCoderIoBase() {
        super(new CanCoderIoInputsAutoLogged());
    }

    public Rotation2d getAngle() {
        return getInputs().rawAngle;
    }
}
