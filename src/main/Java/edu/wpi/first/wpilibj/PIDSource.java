package edu.wpi.first.wpilibj;

/** Measures a process variable for a PID loop. */
public interface PIDSource {

    double pidGet();
}

/** Simple adapter wrapping a {@link java.util.function.DoubleSupplier}. */
class PIDSourceAdapter implements PIDSource {

    private final java.util.function.DoubleSupplier supplier;

    PIDSourceAdapter(java.util.function.DoubleSupplier supplier) {
        this.supplier = supplier;
    }

    @Override
    public double pidGet() {
        return supplier.getAsDouble();
    }
}
