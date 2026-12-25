package frc.constants;

/** Sensor channel, noise and threshold constants. */
public final class SensorConstants {

    private SensorConstants() {
    }

    // Gyro / IMU (MPU6050 in the firmware)
    public static final double GYRO_RATE_THRESHOLD = 0.01;      // rad/s
    public static final double GYRO_DRIFT_DEG_PER_HR = 2.0;
    public static final double IMU_ALPHA = 0.98;               // complementary filter
    public static final double IMU_SAMPLE_RATE = 100.0;        // Hz

    // Encoders (1320 CPR after 30:1 gearbox, 4x decoding)
    public static final double ENCODER_CPR = 1320.0;
    public static final double ENCODER_DISTANCE_PER_PULSE =
            2.0 * Math.PI * RobotConstants.WHEEL_RADIUS / ENCODER_CPR;

    // Distance sensor (HC-SR04)
    public static final double SONAR_MIN_M = 0.02;
    public static final double SONAR_MAX_M = 4.0;
    public static final double SONAR_FOV_DEG = 15.0;
    public static final double OBSTACLE_DISTANCE_M = 0.5;     // stop threshold

    // Battery
    public static final double BATTERY_MIN_V = 10.5;
    public static final double BATTERY_MAX_V = 13.0;

    // Camera / vision
    public static final int CAMERA_WIDTH = 640;
    public static final int CAMERA_HEIGHT = 480;
    public static final int CAMERA_FPS = 30;
    public static final double TARGET_TOLERANCE_DEG = 2.0;

    /** Rate limit used when smoothing sensor readings. */
    public static final double SENSOR_RATE_LIMIT = 100.0;     // Hz
}
