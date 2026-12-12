package frc.lib.transformer.util;

import frc.lib.transformer.Transformer;

public class Limiter<T extends Comparable<T>> implements Transformer<T, T> {
    private T min;
    private T max;

    public Limiter(T min, T max) {
        this.min = min;
        this.max = max;
    }

    private T clamp(T value) {
        if (value.compareTo(max) > 0) {
            return max;
        } else if (value.compareTo(min) < 0) {
            return min;
        } else {
            return value;
        }
    }

    @Override
    public T transformOutput(T value) {
        return clamp(value);
    }

    @Override
    public T transformInput(T value) {
        return clamp(value);
    }
}
