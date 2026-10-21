package org.carlmontrobotics.subsystems;
import org.carlmontrobotics.Constants;
import org.carlmontrobotics.Constants.DrivetrainC;

// math
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveOdometry;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

// wpilib
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.Timer;

import edu.wpi.first.util.sendable.SendableBuilder;

// lib199
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;
import org.carlmontrobotics.lib199.vendorLibs.Elastic;

// rev
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

public class Drivetrain extends SubsystemBase{
  
    private static final int FL = 0;
    private static final int BL = 1;
    private static final int FR = 2;
    private static final int BR = 3;

    // Motors
    private final SparkBase[] motors = new SparkBase[4];

    // Encoders
    private final RelativeEncoder[] encoders = new RelativeEncoder[4];

    // PID
    private final PIDController[] velocityPID = new PIDController[4];

    // kinematics and other things
    private final MecanumDriveKinematics kinematics;
    private ChassisSpeeds currentChassisSpeeds;
    private final MecanumDriveOdometry odometry;

    // Configurations
    private final SparkBaseConfig leftConfig;
    private final SparkBaseConfig rightConfig;

    private MecanumDrive mecanumDrive;
    private final AHRS gyro;

    private boolean isFieldOriented; 
    private boolean isPID; 
    private double gyroOffset;

    private double timeStampLatestGyroError;
    private double timeStampLatestGyroWarning;
    private Elastic.Notification notification;

  public Drivetrain() {

    int[] motorIDs = {
      DrivetrainC.FRONT_LEFT_MOTOR_ID,  // FL
      DrivetrainC.BACK_LEFT_MOTOR_ID,   // BL
      DrivetrainC.FRONT_RIGHT_MOTOR_ID, // FR
      DrivetrainC.BACK_RIGHT_MOTOR_ID   // BR
    };

    // initialize motors, encoders, PID
    for (int i = 0; i < motors.length; i++) {
            motors[i] = MotorControllerFactory.createSpark(motorIDs[i], MotorConfig.NEO);
            encoders[i] = motors[i].getEncoder();
            velocityPID[i] = new PIDController(DrivetrainC.kP, DrivetrainC.kI, DrivetrainC.kD);
    }

    leftConfig = MotorControllerFactory.sparkConfig(MotorConfig.NEO);
    rightConfig = MotorControllerFactory.sparkConfig(MotorConfig.NEO);

    leftConfig.inverted(false); // TODO: check inversions
    rightConfig.inverted(true);

    applyEncoderConfig(leftConfig, rightConfig);
    applyConfig(leftConfig, motors[FL], motors[BL]);
    applyConfig(rightConfig, motors[FR], motors[BR]);

    gyro = new AHRS(NavXComType.kMXP_SPI);
    
    // gyro calibration 
    double initTimestamp = Timer.getFPGATimestamp();
    double currentTimestamp = initTimestamp;
    while (gyro.isCalibrating() && currentTimestamp - initTimestamp < 10) {
      currentTimestamp = Timer.getFPGATimestamp();
      try {
        Thread.sleep(1000); // Wait 1 second
      } catch (InterruptedException e) {
        e.printStackTrace();
        break;
      }
      System.out.println("Calibrating the gyro...");
    }
    System.out.println("NavX-MXP firmware version: " + gyro.getFirmwareVersion());
    System.out.println("Magnetometer is calibrated: " + gyro.isMagnetometerCalibrated());
    
    gyro.reset();

    kinematics = configureKinematics(Constants.DrivetrainC.HALF_LENGTH, Constants.DrivetrainC.HALF_WIDTH);
    currentChassisSpeeds = new ChassisSpeeds();
    odometry = new MecanumDriveOdometry(
        kinematics, 
        Rotation2d.fromDegrees(getHeadingDegrees()), 
        getCurrentWheelPosition()
    );

    mecanumDrive = new MecanumDrive(
      motors[FL]::set,  
      motors[BL]::set,  
      motors[FR]::set, 
      motors[BR]::set
    );

    isFieldOriented = true;
    isPID = false;
    gyroOffset = 0.0;
    notification = new Elastic.Notification(); 

    zeroGyroHeading();
    SmartDashboard.putData(this);
  }

  public void drive(double xSpeed, double ySpeed, double zRotation) {
    if (isPID){
      // ChassisSpeeds targetChassisSpeeds; // TODO
      if (isFieldOriented) {
        // targetChassisSpeeds = 
      } 
      else {
        // targetChassisSpeeds = new ChassisSpeeds(xSpeed, ySpeed, zRotation);
      }
    }
    else {
      if (isFieldOriented) {
        mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, Rotation2d.fromDegrees(getHeadingDegrees()));
      } else {
        mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, new Rotation2d());
      }
    }
  }  

  private void applyConfig(SparkBaseConfig config, SparkBase... motors){
      config.idleMode(IdleMode.kBrake);
      for (SparkBase motor : motors) {
          motor.configure(config, SparkBase.ResetMode.kResetSafeParameters, SparkBase.PersistMode.kPersistParameters);
      }
  } 

  private void applyEncoderConfig(SparkBaseConfig... configs) {
    for (SparkBaseConfig config : configs) {
        config.encoder.velocityConversionFactor(DrivetrainC.VELOCITY_CONVERSION_FACTOR);
        config.encoder.positionConversionFactor(DrivetrainC.POSITION_CONVERSION_FACTOR);
    }
  }

  private MecanumDriveKinematics configureKinematics(double x, double y) {
    return new MecanumDriveKinematics(
        new Translation2d(x, y),   // Front Left
        new Translation2d(x, -y),  // Front Right
        new Translation2d(-x, y),  // Back Left
        new Translation2d(-x, -y)  // Back Right
    );
  }

  public Pose2d getPose() {
      return odometry.getPoseMeters();
  }

  public void changeFieldOriented() {
    this.isFieldOriented = !isFieldOriented;
  }

  public void zeroGyroHeading() {
    gyroOffset = gyro.getAngle(); 
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(Rotation2d.fromDegrees(getHeadingDegrees()), getCurrentWheelPosition(), pose);
  }

  public boolean getIsFieldOriented() {
    return isFieldOriented;
  }

  public double getHeadingDegrees() {
    double gyroAngle = gyro.getAngle();
      if (isFieldOriented) {
          gyroAngle -= gyroOffset;
      }
      return Math.IEEEremainder(-gyroAngle, 360);
  }

  private MecanumDriveWheelSpeeds getCurrentWheelSpeeds() {
    return new MecanumDriveWheelSpeeds(
      encoders[FL].getVelocity(),
      encoders[FR].getVelocity(),
      encoders[BL].getVelocity(),
      encoders[BR].getVelocity()
    );
  }

  private MecanumDriveWheelPositions getCurrentWheelPosition() {
    return new MecanumDriveWheelPositions(
      encoders[FL].getPosition(),
      encoders[FR].getPosition(),
      encoders[BL].getPosition(),
      encoders[BR].getPosition()
    );
  }

  public double getXSpeed() {
    return currentChassisSpeeds.vxMetersPerSecond; 
  }

  public double getYSpeed() {
    return currentChassisSpeeds.vyMetersPerSecond; 
  }

  public double getSpeed() {
    return Math.hypot(currentChassisSpeeds.vxMetersPerSecond, currentChassisSpeeds.vyMetersPerSecond);
  }

  public void stop() {
    mecanumDrive.stopMotor();
  }

  @Override
  public void periodic() {
    currentChassisSpeeds = kinematics.toChassisSpeeds(getCurrentWheelSpeeds());
    odometry.update(Rotation2d.fromDegrees(getHeadingDegrees()),getCurrentWheelPosition());
    if (!gyro.isConnected()) {
      if (isFieldOriented) {
        if (Timer.getFPGATimestamp() - timeStampLatestGyroError > 5) {
          Elastic.sendNotification(notification.withLevel(Elastic.NotificationLevel.ERROR)
            .withDisplaySeconds(5)
            .withTitle("GYRO")
            .withDescription("The NavX Gyro is currently disconnected while driving in field oriented"));
            timeStampLatestGyroError = Timer.getFPGATimestamp();
        }
      }
    else {
      if (Timer.getFPGATimestamp() - timeStampLatestGyroWarning > 60) {
        Elastic.sendNotification(notification.withDisplaySeconds(5)
            .withTitle("GYRO")
            .withDescription("The NavX Gyro is currently disconnected")
            .withLevel(Elastic.NotificationLevel.WARNING));
        timeStampLatestGyroWarning = Timer.getFPGATimestamp();
      }
    }
    }
  }
  
  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addBooleanProperty("Field Oriented", this::getIsFieldOriented, (value) -> this.isFieldOriented = value);
    
    // gyro
    builder.addDoubleProperty("Gyro/Gyro Angle (Degrees)", this::getHeadingDegrees, null);
    builder.addBooleanProperty("Gyro/Connected", gyro::isConnected, null);
    builder.addBooleanProperty("Gyro/Is Calibrating", gyro::isCalibrating, null);
    
    // odometry
    builder.addDoubleArrayProperty("Robot Position (X, Y, Rotation)", 
      () -> new double[] { 
        odometry.getPoseMeters().getX(), 
        odometry.getPoseMeters().getY(), 
        odometry.getPoseMeters().getRotation().getDegrees() }, null);

    // velocities
    builder.addDoubleProperty("Speeds/XSpeed (m/s)", this::getXSpeed, null);
    builder.addDoubleProperty("Speeds/YSpeed (m/s)", this::getYSpeed, null);
    builder.addDoubleProperty("Speeds/Total Speed (m/s)", this::getSpeed, null);
    
    // motors
    builder.addDoubleProperty("Motors/FL Current (A)", motors[FL]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BL Current (A)", motors[BL]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/FR Current (A)", motors[FR]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BR Current (A)", motors[BR]::getOutputCurrent, null);
  }
}
