package org.firstinspires.ftc.teamcode.config;

public final class
lancersBotConfig {

    //Motor configurations from the hardware map
    public static final String FRONT_LEFT_MOTOR = "frontLeftMotor"; // CH motor port 4
    public static final String REAR_LEFT_MOTOR = "rearLeftMotor"; // CH motor port 1
    public static final String FRONT_RIGHT_MOTOR = "frontRightMotor"; // CH motor port 3
    public static final String REAR_RIGHT_MOTOR = "rearRightMotor"; // CH motor port 2

    public final static String INTAKE_MOTOR = "intakeMotor"; // EH motor port 2
    public final static String OUTTAKE_MOTOR = "outtakeMotor"; // EH motor port 0
    public final static String OUTTAKE_MOTOR_TWO = "outtakeMotorTwo"; // EH motor port 1

    public final static String X_POD = FRONT_LEFT_MOTOR;
    public final static String Y_POD = "odo_ex";

    /*
    Not using these
    public final static String OUTTAKE_NECTAR = "outtakeNectar";
    public final static String OUTTAKE_NECTAR_TWO = "outtakeNectarTwo";
    */

    // odopod offsets: 2.48x, 0.56y
   public final static String OUTTAKE_ROTATION_MOTOR = "outtakeRotationMotor";

    public final static String OUTTAKE_SERVO = "outtakeServo"; // EH servo port 0

    public final static String LIMELIGHT = "limelight";

    public final static String PINPOINT = "odo"; // Encoder port 3 on CH
}