package org.firstinspires.ftc.teamcode.config;

public final class
lancersBotConfig {

    //Motor configurations from the hardware map
    public static final String FRONT_LEFT_MOTOR = "frontLeftMotor"; // EH motor port 3
    public static final String REAR_LEFT_MOTOR = "rearLeftMotor"; // EH motor port 0
    public static final String FRONT_RIGHT_MOTOR = "frontRightMotor"; // EH motor port 2
    public static final String REAR_RIGHT_MOTOR = "rearRightMotor"; // EH motor port 1

    public final static String INTAKE_MOTOR = "intakeMotor"; // CH motor port 0
    public final static String OUTTAKE_MOTOR = "outtakeMotor"; // CH motor port 1
    public final static String OUTTAKE_MOTOR_TWO = "outtakeMotorTwo"; // CH motor port 2
    /*
    Not using these
    public final static String OUTTAKE_NECTAR = "outtakeNectar";
    public final static String OUTTAKE_NECTAR_TWO = "outtakeNectarTwo";
    */

    public final static String IMU = "imu_ex"; // I2C bus 1 on EH
    // odopod offsets: 2.48x, 0.56y
    /*
    Not using these this comp
   public final static String OUTTAKE_ROTATION_MOTOR = "outtakeRotationMotor";

    public final static String OUTTAKE_SERVO = "outtakeServo"; // EH servo port 0

    public final static String LIMELIGHT = "limelight";
    */
    public final static String PINPOINT = "odo"; // I2C bus 1 on CH
}