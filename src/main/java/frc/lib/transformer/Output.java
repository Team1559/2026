package frc.lib.transformer;

import java.util.function.Consumer;

@FunctionalInterface
public interface Output<O> extends Consumer<O> {
    void set(O value);

    @Override
    default void accept(O t) {
        set(t);
    }

    default <T> Output<T> transform(OutputTransformer<T, O> transform) {
        return new Output<T>() {
            @Override
            public void set(T value) {
                Output.this.set(transform.transformOutput(value));
            }
        };
    }

    public static <O> Output<O> from(Consumer<O> consumer) {
        return consumer::accept;
    }
}
