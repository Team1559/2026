package frc.lib.transformer.util;

import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

import frc.lib.transformer.Transformer;
import frc.lib.util.UnitUtil;

public class UnitOffsetter<U extends Unit, T extends Measure<U>> implements Transformer<T, T> {
    private T offset;

    public UnitOffsetter(T offset) {
        this.offset = offset;
    }

    @Override
    public T transformInput(T value) {
        return UnitUtil.safeCast(value.minus(offset));
    }

    @Override
    public T transformOutput(T value) {
        return UnitUtil.safeCast(value.plus(offset));
    }
}
