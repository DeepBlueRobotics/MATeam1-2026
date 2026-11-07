package org.carlmontrobotics.subsystems;

import static org.carlmontrobotics.Constants.DrivetrainC.*;

// math
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveOdometry;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.HolonomicDriveController;
import edu.wpi.first.math.controller.PIDController;
// wpilib
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.Timer; 
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import edu.wpi.first.util.sendable.SendableBuilder;

// lib199
import org.carlmontrobotics.lib199.MotorControllerFactory;
import org.carlmontrobotics.lib199.vendorLibs.Elastic;

// rev
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

public class Drivetrain extends SubsystemBase{

    // hardware
    private SparkBase[] motors;
    private RelativeEncoder[] encoders;
    private SparkClosedLoopController[] pidControllers;
    private ProfiledPIDController thetaController;
    private HolonomicDriveController controller;
    private PIDController[] translationControllers;
    
    private final AHRS gyro;
    private MecanumDrive mecanumDrive;

    // kinematics etc
    private final MecanumDriveKinematics kinematics;
    private final MecanumDriveOdometry odometry;
    private ChassisSpeeds currentChassisSpeeds;
    private ChassisSpeeds targetChassisSpeeds;
    private Pose2d currentPosition;
    private Pose2d targetPosition;

    // Configurations
    private SparkBaseConfig sparkBaseConfig;

    private boolean isFieldOriented = true;
    private boolean isPID = false;
    private double gyroOffset;
    private double timeStampLatestGyroError = 0.0;
    private double timeStampLatestGyroWarning = 0.0;
    private Elastic.Notification notification = new Elastic.Notification(); 

  public Drivetrain() {

    // #region gyro calibration 
    gyro = new AHRS(NavXComType.kMXP_SPI);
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
    if (gyro.isConnected()){
      System.out.println("Gyro is connected: " + gyro.isConnected());
    }
    System.out.println("Field oriented mode: " + isFieldOriented);
    gyro.reset();
    zeroGyroHeading(); 
    // #endregion

    // config
    applyConfig();

    // initialize motors, encoders, etc
    motors = new SparkBase[4];
    encoders = new RelativeEncoder[4];
    pidControllers = new SparkClosedLoopController[4];
    for (int i = 0; i < motors.length; i++) {
      if (i == FL || i == BL) {
          sparkBaseConfig.inverted(true);
      } else {
          sparkBaseConfig.inverted(false);
      }
      motors[i] = MotorControllerFactory.createSpark(motorIDs[i], DT_MOTOR_TYPE, sparkBaseConfig);
      encoders[i] = motors[i].getEncoder();
      pidControllers[i] = motors[i].getClosedLoopController(); 
    }
    
    // position controllers
    thetaController = new ProfiledPIDController(
      kP_ROTATION,
      kI_ROTATION, 
      kD_ROTATION, 
    new TrapezoidProfile.Constraints(MAX_ANGULAR_SPEED_RPS, MAX_ANGULAR_ACCEL_RPS2)
    );
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    translationControllers = new PIDController[2]; 
    translationControllers[X] = new PIDController(kP_TRANSLATION, kI_TRANSLATION, kD_TRANSLATION); 
    translationControllers[Y] = new PIDController(kP_TRANSLATION, kI_TRANSLATION, kD_TRANSLATION);
    
    controller = new HolonomicDriveController(
        translationControllers[X], 
        translationControllers[Y], 
        thetaController
    );

    // kinematics, odometry, etc
    kinematics = configureKinematics(WHEEL_BASE, TRACK_WIDTH);
    currentChassisSpeeds = new ChassisSpeeds();

    odometry = new MecanumDriveOdometry(
      kinematics, 
      Rotation2d.fromDegrees(getHeadingDegrees()), 
      getCurrentWheelPosition()
    );

    mecanumDrive = new MecanumDrive(
      this::setFL,  
      this::setBL,  
      this::setFR, 
      this::setBR
    );
    SmartDashboard.putData(this);
  }
 
  //#region drive method
  public void drive(double forward, double strafe, double rotate) {
    double xMetersPerSecond = forward * MAX_SPEED_MPS;
    double yMetersPerSecond = strafe * MAX_SPEED_MPS;
    double zRadiansPerSecond = rotate * MAX_ANGULAR_SPEED_RPS; 

    double accelX = (xMetersPerSecond - currentChassisSpeeds.vxMetersPerSecond) / robotPeriod;
    double accelY = (yMetersPerSecond - currentChassisSpeeds.vyMetersPerSecond) / robotPeriod;
    double accelXY = Math.hypot(accelX, accelY);

    if (forward == 0 && strafe == 0) {
        xMetersPerSecond = 0.0;
        yMetersPerSecond = 0.0;
    } else if (accelXY > MAX_ACCELERATION_MPS2) {
        double accelAngle = Math.atan2(accelY, accelX);
        double limitedAccelX = MAX_ACCELERATION_MPS2 * Math.cos(accelAngle);
        double limitedAccelY = MAX_ACCELERATION_MPS2 * Math.sin(accelAngle);
        xMetersPerSecond = currentChassisSpeeds.vxMetersPerSecond + (limitedAccelX * robotPeriod);
        yMetersPerSecond = currentChassisSpeeds.vyMetersPerSecond + (limitedAccelY * robotPeriod);
    }

      if (isFieldOriented) {
        mecanumDrive.driveCartesian(forward, strafe, rotate, Rotation2d.fromDegrees(getHeadingDegrees()));
      } else {
        mecanumDrive.driveCartesian(forward, strafe, rotate, new Rotation2d());
      }
    }
    
  // #endregion
  public void driveToPoint(double targetX, double targetY, Rotation2d targetR){
    currentPosition = getPose();
    targetPosition = new Pose2d(targetX, targetY, targetR);
    
    ChassisSpeeds fieldRelativeSpeeds = controller.calculate(
        currentPosition, 
        targetPosition, 
        0.0,  //target velocity
        targetR 
    );
    
    targetChassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
        fieldRelativeSpeeds.vxMetersPerSecond,
        fieldRelativeSpeeds.vyMetersPerSecond,
        fieldRelativeSpeeds.omegaRadiansPerSecond,
        currentPosition.getRotation() 
    );
    
    MecanumDriveWheelSpeeds wheelSpeeds = kinematics.toWheelSpeeds(targetChassisSpeeds);
    wheelSpeeds.desaturate(MAX_SPEED_MPS);
    
    pidControllers[FL].setSetpoint(wheelSpeeds.frontLeftMetersPerSecond, SparkBase.ControlType.kVelocity);
    pidControllers[FR].setSetpoint(wheelSpeeds.frontRightMetersPerSecond, SparkBase.ControlType.kVelocity);
    pidControllers[BL].setSetpoint(wheelSpeeds.rearLeftMetersPerSecond, SparkBase.ControlType.kVelocity);
    pidControllers[BR].setSetpoint(wheelSpeeds.rearRightMetersPerSecond, SparkBase.ControlType.kVelocity);
  }
  
  private SparkBaseConfig applyConfig(){
    sparkBaseConfig = MotorControllerFactory.sparkConfig(DT_MOTOR_TYPE);
    sparkBaseConfig.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
    sparkBaseConfig.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
    sparkBaseConfig.closedLoop.pid(kP, kI, kD);
    return sparkBaseConfig;
  }

  private MecanumDriveKinematics configureKinematics(double x, double y) {
    return new MecanumDriveKinematics(
      new Translation2d(x / 2.0, y / 2.0), // FL
      new Translation2d(x / 2.0, -y / 2.0), // FR
      new Translation2d(-x / 2.0, y / 2.0), // BL
      new Translation2d(-x / 2.0, -y / 2.0) // BR
    );
  }
//#region speed setters
  public void setFL(double setSpeed){
    if (isPID) {
      pidControllers[FL].setSetpoint(setSpeed*MAX_SPEED_MPS, SparkBase.ControlType.kVelocity);
    } else {
      motors[FL].set(setSpeed);
    }
  }
  public void setBL(double setSpeed){
    if (isPID) {
      pidControllers[BL].setSetpoint(setSpeed*MAX_SPEED_MPS, SparkBase.ControlType.kVelocity);
    } else {
      motors[BL].set(setSpeed);
    }
  }
  public void setFR(double setSpeed){
    if (isPID) {
      pidControllers[FR].setSetpoint(setSpeed*MAX_SPEED_MPS, SparkBase.ControlType.kVelocity);
    } else {
      motors[FR].set(setSpeed);
    }
  }
  public void setBR(double setSpeed){
    if (isPID) {
      pidControllers[BR].setSetpoint(setSpeed*MAX_SPEED_MPS, SparkBase.ControlType.kVelocity);
    } else {
      motors[BR].set(setSpeed);
    }
  }
//#endregion
  
  public void changeFieldOriented() {
    this.isFieldOriented = !isFieldOriented;
  }

  public void calibrateGyro(){

  }

  public void zeroGyroHeading() {
    gyroOffset = gyro.getAngle(); 
    System.out.println("Reset gyro heading");
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(Rotation2d.fromDegrees(getHeadingDegrees()), getCurrentWheelPosition(), pose);
  }

  public void stop() {
    mecanumDrive.stopMotor();
  }

  // #region getter methods
  public boolean getIsFieldOriented() {
    return isFieldOriented;
  }

  public double getHeadingDegrees() {
    double gyroAngle = gyro.getAngle();
      gyroAngle -= gyroOffset;
    return Math.IEEEremainder(-gyroAngle, 360);
  }

  private MecanumDriveWheelPositions getCurrentWheelPosition() {
    return new MecanumDriveWheelPositions(
      encoders[FL].getPosition(),
      encoders[FR].getPosition(),
      encoders[BL].getPosition(),
      encoders[BR].getPosition()
    );
  }

  private MecanumDriveWheelSpeeds getCurrentWheelSpeeds() {
    return new MecanumDriveWheelSpeeds(
      encoders[FL].getVelocity(),
      encoders[FR].getVelocity(),
      encoders[BL].getVelocity(),
      encoders[BR].getVelocity()
    );
  }

  public Pose2d getPose() {
    return odometry.getPoseMeters();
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

  public double getAcceleration(){
    return Math.hypot(gyro.getWorldLinearAccelX(), gyro.getWorldLinearAccelY());
  }

  public double getGyroRate() {
    return gyro.getRate();
  }

  // #endregion

  @Override
  public void periodic() {
    currentChassisSpeeds = kinematics.toChassisSpeeds(getCurrentWheelSpeeds());
    odometry.update(Rotation2d.fromDegrees(getHeadingDegrees()),getCurrentWheelPosition());
    //gyro
    if (!gyro.isConnected()) {
      if (isFieldOriented) {
        // isFieldOriented = false; 
        if (Timer.getFPGATimestamp() - timeStampLatestGyroError > 5) {
          Elastic.sendNotification(notification.withLevel(Elastic.NotificationLevel.ERROR)
            .withDisplaySeconds(5)
            .withTitle("GYRO")
            .withDescription("The NavX Gyro is currently disconnected while driving in field oriented"));
            timeStampLatestGyroError = Timer.getFPGATimestamp();
        }
      } else {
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

  // #region sendables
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

    // acceleration
    builder.addDoubleProperty("Acceleration (m/s^2)", this::getAcceleration, null);

    // PID
    builder.addDoubleProperty("PID/kP Value",() -> kP, (value) -> kP = value);
    builder.addDoubleProperty("PID/kI Value",() -> kI, (value) -> kI = value);
    builder.addDoubleProperty("PID/kD Value",() -> kD, (value) -> kD = value);
    builder.addBooleanProperty("PID/PID Active", () -> this.isPID, (value) -> this.isPID = value);
    builder.addDoubleProperty("PID/FL Velocity Error", () -> targetChassisSpeeds == null ? 0.0 : kinematics.toWheelSpeeds(targetChassisSpeeds).frontLeftMetersPerSecond - encoders[FL].getVelocity(), null);
    builder.addDoubleProperty("PID/FR Velocity Error", () -> targetChassisSpeeds == null ? 0.0 : kinematics.toWheelSpeeds(targetChassisSpeeds).frontRightMetersPerSecond - encoders[FR].getVelocity(), null);
    builder.addDoubleProperty("PID/BL Velocity Error", () -> targetChassisSpeeds == null ? 0.0 : kinematics.toWheelSpeeds(targetChassisSpeeds).rearLeftMetersPerSecond - encoders[BL].getVelocity(), null);
    builder.addDoubleProperty("PID/BR Velocity Error", () -> targetChassisSpeeds == null ? 0.0 : kinematics.toWheelSpeeds(targetChassisSpeeds).rearRightMetersPerSecond - encoders[BR].getVelocity(), null);
        
    // motors
    builder.addDoubleProperty("Motors/FL Current (A)", motors[FL]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BL Current (A)", motors[BL]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/FR Current (A)", motors[FR]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BR Current (A)", motors[BR]::getOutputCurrent, null);
  }
  // #endregion
}
