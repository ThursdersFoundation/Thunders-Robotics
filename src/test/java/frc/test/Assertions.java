package frc.tests;

/** Minimal assertion harness so tests run with plain `java` (no JUnit dep). */
public final class Assertions {

    private Assertions() {
    }

    public static int checks = 0;
    public static int failures = 0;

    public static void check(boolean condition, String label) {
        checks++;
        if (!condition) {
            failures++;
            System.err.println("FAIL: " + label);
        }
    }

    public static void checkEquals(double expected, double actual, double tol, String label) {
        checks++;
        if (Double.isNaN(expected) || Math.abs(expected - actual) > tol) {
            failures++;
            System.err.printf("FAIL: %s expected=%g actual=%g%n", label, expected, actual);
        }
    }

    public static void report(String suite) {
        System.out.printf("[%s] %d checks, %d failures%n", suite, checks, failures);
        if (failures > 0) {
            System.exit(1);
        }
    }

    public static void reset() {
        checks = 0;
        failures = 0;
    }
}
