package frc.lib.transformer.util;

import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

import frc.lib.transformer.Transformer;
import frc.lib.util.UnitUtil;

public class UnitRatio<U extends Unit, T extends Measure<U>> implements Transformer<T, T> {
    private final double reductionRatio;

    public UnitRatio(double reductionRatio) {
        this.reductionRatio = reductionRatio;
    }

    @Override
    public T transformInput(T value) {
        return UnitUtil.safeCast(value.div(reductionRatio));
    }

    @Override
    public T transformOutput(T value) {
        return UnitUtil.safeCast(value.times(reductionRatio));
    }
}
