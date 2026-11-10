package org.carlmontrobotics.subsystems;

import static org.carlmontrobotics.Constants.DrivetrainC.*;

// math
import edu.wpi.first.math.geometry.Rotation2d;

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
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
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
    
    private final AHRS gyro;
    private MecanumDrive mecanumDrive;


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

    mecanumDrive = new MecanumDrive(
      this::setFL,  
      this::setBL,  
      this::setFR, 
      this::setBR
    );
    SmartDashboard.putData(this);
  }
 
  //#region drive methods
  public void drive(double forward, double strafe, double rotate) {
    if (isFieldOriented) {
      mecanumDrive.driveCartesian(forward, strafe, rotate, Rotation2d.fromDegrees(getHeadingDegrees()));
    } else {
      mecanumDrive.driveCartesian(forward, strafe, rotate, new Rotation2d());
    }
  }
  // #endregion
  
  private SparkBaseConfig applyConfig(){
    sparkBaseConfig = MotorControllerFactory.sparkConfig(DT_MOTOR_TYPE);
    sparkBaseConfig.encoder
      .positionConversionFactor(POSITION_CONVERSION_FACTOR)
      .velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
    sparkBaseConfig
      .idleMode(IdleMode.kBrake)
      .closedLoop.pid(velocitykP, velocitykI, velocitykD);
    return sparkBaseConfig;
  }
//#region speed setters
  public void setFL(double setSpeed){
    if (isPID) {
      pidControllers[FL].setSetpoint(setSpeed*MAX_SPEED_MPS, ControlType.kVelocity);
    } else {
      motors[FL].set(setSpeed);
    }
  }
  public void setBL(double setSpeed){
    if (isPID) {
      pidControllers[BL].setSetpoint(setSpeed*MAX_SPEED_MPS, ControlType.kVelocity);
    } else {
      motors[BL].set(setSpeed);
    }
  }
  public void setFR(double setSpeed){
    if (isPID) {
      pidControllers[FR].setSetpoint(setSpeed*MAX_SPEED_MPS, ControlType.kVelocity);
    } else {
      motors[FR].set(setSpeed);
    }
  }
  public void setBR(double setSpeed){
    if (isPID) {
      pidControllers[BR].setSetpoint(setSpeed*MAX_SPEED_MPS, ControlType.kVelocity);
    } else {
      motors[BR].set(setSpeed);
    }
  }
//#endregion
  
  public void setIsPID(boolean active) { 
    this.isPID = active; 
  }

  public void changeFieldOriented() {
    this.isFieldOriented = !isFieldOriented;
  }

  public void zeroGyroHeading() {
    gyroOffset = gyro.getAngle(); 
    System.out.println("Reset gyro heading");
  }

  public void stop() {
    mecanumDrive.stopMotor();
    for (int i = 0; i<motors.length; i++){
      motors[i].set(0.0);
    }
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

  public double getHeadingRadians() {
    return Math.toRadians(getHeadingDegrees());
  }

  public double getPitch() {
    return gyro.getPitch(); // deg
  }

  public double getPitchVelocity() {
    return gyro.getRawGyroX(); // deg/sec
  }

  public double getAcceleration(){
    return Math.hypot(gyro.getWorldLinearAccelX(), gyro.getWorldLinearAccelY());
  }

  // #endregion

  @Override
  public void periodic() {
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
    
    // acceleration
    builder.addDoubleProperty("Acceleration (m/s^2)", this::getAcceleration, null);

    // PID
    builder.addDoubleProperty("PID/kP Value",() -> velocitykP, (value) -> velocitykP = value);
    builder.addDoubleProperty("PID/kI Value",() -> velocitykI, (value) -> velocitykI = value);
    builder.addDoubleProperty("PID/kD Value",() -> velocitykD, (value) -> velocitykD = value);
    builder.addBooleanProperty("PID/PID Active", () -> this.isPID, (value) -> this.isPID = value);
    // motors
    builder.addDoubleProperty("Motors/FL Current (A)", motors[FL]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BL Current (A)", motors[BL]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/FR Current (A)", motors[FR]::getOutputCurrent, null);
    builder.addDoubleProperty("Motors/BR Current (A)", motors[BR]::getOutputCurrent, null);
  }
  // #endregion
}