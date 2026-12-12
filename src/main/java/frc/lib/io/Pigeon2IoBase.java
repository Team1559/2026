package frc.lib.io;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.math.geometry.Rotation2d;

import frc.lib.core.LoggableIo;

public class Pigeon2IoBase extends LoggableIo<Pigeon2IoBase.GyroInputs> {
    @AutoLog
    public static abstract class GyroInputs implements LoggableInputs {
        public Rotation2d yaw = Rotation2d.ZERO;
        public Rotation2d pitch = Rotation2d.ZERO;
        public Rotation2d roll = Rotation2d.ZERO;
    }

    public Pigeon2IoBase() {
        super(new GyroInputsAutoLogged());
    }

    public Rotation2d getPitch() {
        return getInputs().pitch;
    }

    public Rotation2d getRoll() {
        return getInputs().roll;
    }

    public Rotation2d getYaw() {
        return getInputs().yaw;
    }
}
