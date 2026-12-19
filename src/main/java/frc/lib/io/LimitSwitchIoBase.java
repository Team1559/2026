package frc.lib.io;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.inputs.LoggableInputs;

import frc.lib.core.LoggableIo;
import frc.lib.transformer.Input;

public class LimitSwitchIoBase extends LoggableIo<LimitSwitchIoBase.LimitSwitchIoInputs>
        implements Input<Boolean> {
    @AutoLog
    public abstract static class LimitSwitchIoInputs implements LoggableInputs {
        public boolean atLimit = false;
    }

    public LimitSwitchIoBase() {
        super(new LimitSwitchIoInputsAutoLogged());
    }

    @Override
    public Boolean get() {
        return getInputs().atLimit;
    }
}
