package frc.lib.transformer;

import java.util.function.Supplier;

@FunctionalInterface
public interface Input<I> extends Supplier<I> {
    I get();

    default <T> Input<T> transform(InputTransformer<I, T> transform) {
        return new Input<T>() {
            @Override
            public T get() {
                return transform.transformInput(Input.this.get());
            }
        };
    }

    public static <I> Input<I> from(Supplier<I> supplier) {
        return supplier::get;
    }
}
