package org.carlmontrobotics.subsystems;
import org.carlmontrobotics.Constants; 

// math
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveOdometry;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.math.kinematics.ChassisSpeeds;


// wpilib
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.drive.MecanumDrive;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Timer;

// lib199
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

// rev
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.wpilibj.SPI;

public class Drivetrain extends SubsystemBase{
    
    // Motors
    private final SparkBase frontLeft;
    private final SparkBase backLeft;
    private final SparkBase frontRight;
    private final SparkBase backRight;

    // Encoders
    private final RelativeEncoder frontLeftEncoder;
    private final RelativeEncoder backLeftEncoder;
    private final RelativeEncoder frontRightEncoder;
    private final RelativeEncoder backRightEncoder;

    // kinematics and other things
    private final MecanumDriveKinematics kinematics;
    private ChassisSpeeds currentChassisSpeeds;
    private final MecanumDriveOdometry odometry;

    // Configurations
    private final SparkMaxConfig leftConfig;
    private final SparkMaxConfig rightConfig;

    private MecanumDrive mecanumDrive;
    private final AHRS gyro;

    private boolean isFieldOriented; 
    private double gyroOffset;

    // field for visualization
    private final Field2d field;

  public Drivetrain() {

    // initialize motors
    frontLeft = MotorControllerFactory.createSpark(Constants.DrivetrainC.FRONT_LEFT_MOTOR_ID, MotorConfig.NEO);
    backLeft = MotorControllerFactory.createSpark(Constants.DrivetrainC.BACK_LEFT_MOTOR_ID, MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(Constants.DrivetrainC.FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(Constants.DrivetrainC.BACK_RIGHT_MOTOR_ID, MotorConfig.NEO);
    
    // initialize encoders
    frontLeftEncoder = ((SparkMax) frontLeft).getEncoder();
    backLeftEncoder = ((SparkMax) backLeft).getEncoder();
    frontRightEncoder = ((SparkMax) frontRight).getEncoder();
    backRightEncoder = ((SparkMax) backRight).getEncoder();

    leftConfig = new SparkMaxConfig();
    rightConfig = new SparkMaxConfig();
    leftConfig.inverted(false);
    rightConfig.inverted(true);

    applyEncoderConfig(leftConfig, rightConfig);
    applyConfig(leftConfig, frontLeft, backLeft);
    applyConfig(rightConfig, frontRight, backRight);

    gyro = new AHRS(NavXComType.kMXP_SPI);

    // gyro callibration 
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
    gyro.reset();

    var initialPositions = getCurrentWheelPosition();

    kinematics = configureKinematics(Constants.DrivetrainC.HALF_LENGTH, Constants.DrivetrainC.HALF_WIDTH);
    currentChassisSpeeds = new ChassisSpeeds();
    odometry = new MecanumDriveOdometry(
        kinematics, 
        Rotation2d.fromDegrees(getHeadingDegrees()), 
        getCurrentWheelPosition()
    );

    mecanumDrive = new MecanumDrive(
      frontLeft::set,  
      backLeft::set,  
      frontRight::set, 
      backRight::set
    );

    System.out.println("NavX-MXP firmware version: " + gyro.getFirmwareVersion());
    System.out.println("Magnetometer is calibrated: " + gyro.isMagnetometerCalibrated());

    isFieldOriented = true;
    gyroOffset = 0.0;

    zeroGyroHeading();
    field = new Field2d();
  }

  public void drive(double xSpeed, double ySpeed, double zRotation) {
    if (isFieldOriented) {
      mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, Rotation2d.fromDegrees(getHeadingDegrees()));
    } else {
      mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, new Rotation2d());
    }
  }  

  private void applyConfig(SparkMaxConfig config, SparkBase... motors){
      config.idleMode(IdleMode.kBrake);
      for (SparkBase motor : motors) {
          motor.configure(config, SparkBase.ResetMode.kResetSafeParameters, SparkBase.PersistMode.kPersistParameters);
      }
  } 

  private void applyEncoderConfig(SparkMaxConfig... configs) {
    for (SparkMaxConfig config : configs) {
        config.encoder.velocityConversionFactor(Constants.DrivetrainC.VELOCITY_CONVERSION_FACTOR);
        config.encoder.positionConversionFactor(Constants.DrivetrainC.POSITION_CONVERSION_FACTOR);
    }
  }


  private MecanumDriveKinematics configureKinematics(double x, double y) {
    return new MecanumDriveKinematics(
        new Translation2d(x, y),   // Front Left
        new Translation2d(-x, y),  // Back Left
        new Translation2d(x, -y),  // Front Right
        new Translation2d(-x, -y)  // Back Right
    );
}

  public void setIsFieldOriented(boolean isFieldOriented) {
    this.isFieldOriented = isFieldOriented;
  }

  public void changeMode() {
    isFieldOriented = !isFieldOriented;
  }

  public void zeroGyroHeading() {
    gyroOffset = gyro.getAngle();
  }

  public boolean getIsFieldOriented() {
    return isFieldOriented;
  }

  public double getHeadingDegrees() {
    double gyroAngle = gyro.getAngle();
      if (isFieldOriented) {
          gyroAngle -= gyroOffset;
      }
      return Math.IEEEremainder(gyroAngle, 360);
  }

  private MecanumDriveWheelSpeeds getCurrentWheelSpeeds() {
    return new MecanumDriveWheelSpeeds(
      frontLeftEncoder.getVelocity(),
      backLeftEncoder.getVelocity(),
      frontRightEncoder.getVelocity(),
      backRightEncoder.getVelocity()
      );
    }

  private MecanumDriveWheelPositions getCurrentWheelPosition(){
    return new MecanumDriveWheelPositions(
      frontLeftEncoder.getPosition(),
      backLeftEncoder.getPosition(),
      frontRightEncoder.getPosition(),
      backRightEncoder.getPosition()
      );
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(
        Rotation2d.fromDegrees(getHeadingDegrees()), 
        getCurrentWheelPosition(), 
        pose
    );
    field.setRobotPose(pose);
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
    field.setRobotPose(odometry.getPoseMeters());
  }
  
  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addBooleanProperty("Field Oriented", this::getIsFieldOriented, (value) -> this.setIsFieldOriented(value));
    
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
    
    // motor monitoring
    builder.addDoubleProperty("Motors/FL Output", frontLeft::getAppliedOutput, null);
    builder.addDoubleProperty("Motors/BL Output", backLeft::getAppliedOutput, null);
    builder.addDoubleProperty("Motors/FR Output", frontRight::getAppliedOutput, null);
    builder.addDoubleProperty("Motors/BR Output", backRight::getAppliedOutput, null);

    builder.addDoubleProperty("Motors/FL Current (A)", frontLeft::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BL Current (A)", backLeft::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/FR Current (A)", frontRight::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BR Current (A)", backRight::getOutputCurrent, null);
  }
}
