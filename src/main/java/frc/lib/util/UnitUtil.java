package frc.lib.util;

import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

public class UnitUtil {
    @SuppressWarnings("unchecked") // Units library allows for this
    public static <U extends Unit, T extends Measure<U>> T safeCast(Measure<U> value) {
        return (T) value;
    }
}
