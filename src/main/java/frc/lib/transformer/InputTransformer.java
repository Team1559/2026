package frc.lib.transformer;

public interface InputTransformer<T, S> {
    S transformInput(T value);
}
