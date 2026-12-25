package edu.wpi.first.wpilibj;

/** Digital input shim (limit switches, beam breaks). */
public class DigitalInput {

    private final java.util.function.BooleanSupplier getter;

    public DigitalInput(int channel) {
        this(() -> false);
    }

    public DigitalInput(java.util.function.BooleanSupplier getter) {
        this.getter = getter;
    }

    public boolean get() {
        return getter.getAsBoolean();
    }
}
