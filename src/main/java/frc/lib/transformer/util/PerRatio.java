package frc.lib.transformer.util;

import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.units.measure.Per;

import frc.lib.transformer.Transformer;
import frc.lib.util.UnitUtil;

public class PerRatio<U extends Unit, V extends Unit, T extends Measure<U>, S extends Measure<V>>
        implements Transformer<T, S> {
    private final Per<U, V> reductionRatio;

    public PerRatio(Per<U, V> reductionRatio) {
        this.reductionRatio = reductionRatio;
    }

    @Override
    public S transformInput(T value) {
        return UnitUtil.safeCast(value.divideRatio(reductionRatio));
    }

    @Override
    public T transformOutput(S value) {
        return UnitUtil.safeCast(value.timesRatio(reductionRatio));
    }
}
