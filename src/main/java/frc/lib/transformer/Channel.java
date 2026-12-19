package frc.lib.transformer;

import java.util.function.Consumer;
import java.util.function.Supplier;

public interface Channel<T> extends Input<T>, Output<T> {
    default <S> Channel<S> transform(Transformer<T, S> transform) {
        return new Channel<S>() {
            @Override
            public void set(S value) {
                Channel.this.set(transform.transformOutput(value));
            }

            @Override
            public S get() {
                return transform.transformInput(Channel.this.get());
            }
        };
    }

    public static <T> Channel<T> from(Supplier<T> input, Consumer<T> output) {
        return new Channel<T>() {
            @Override
            public void set(T value) {
                output.accept(value);
            }

            @Override
            public T get() {
                return input.get();
            }
        };
    }
}
