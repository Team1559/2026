package frc.lib.transformer;

public interface OutputTransformer<S, T> {
    T transformOutput(S value);
}
