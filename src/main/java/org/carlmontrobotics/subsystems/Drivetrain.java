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
    private boolean isGyroHeadingInverted = true;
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
      sparkBaseConfig.inverted(MOTOR_INVERTED[i]);
      motors[i] = MotorControllerFactory.createSpark(motorIDs[i], DT_MOTOR_TYPE, sparkBaseConfig);
      encoders[i] = motors[i].getEncoder();
      pidControllers[i] = motors[i].getClosedLoopController(); 
    }

    mecanumDrive = new MecanumDrive(
      speed -> setWheelSpeed(FL, speed),
      speed -> setWheelSpeed(BL, speed),
      speed -> setWheelSpeed(FR, speed),
      speed -> setWheelSpeed(BR, speed)
    );
    SmartDashboard.putData(this);
  }
 
  //#region drive method
  public void drive(double forward, double strafe, double rotate) {
    mecanumDrive.driveCartesian(
      forward, 
      strafe, 
      rotate, 
      isFieldOriented ? Rotation2d.fromDegrees(getHeadingDegrees()) 
                      : new Rotation2d());
  }
  // #endregion
  
  private SparkBaseConfig applyConfig(){
    sparkBaseConfig = MotorControllerFactory.sparkConfig(DT_MOTOR_TYPE);
    sparkBaseConfig.encoder
      .positionConversionFactor(POSITION_CONVERSION_FACTOR)
      .velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
    sparkBaseConfig
      .idleMode(IdleMode.kBrake)
      .closedLoop
        .pid(kP, kI, kD)
        .maxMotion
          .maxAcceleration(MAX_ACCELERATION_MPS2)
          .allowedProfileError(ALLOWED_PROFILE_ERROR);
    return sparkBaseConfig;
  }
//#region speed setter
  private void setWheelSpeed(int wheel, double setSpeed) {
    if (isPID) {
      pidControllers[wheel].setSetpoint(setSpeed * MAX_SPEED_MPS, ControlType.kMAXMotionVelocityControl);
    } else {
      motors[wheel].set(setSpeed);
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
    System.out.println("Gyro heading was reset");
  }

  public void stop() {
    mecanumDrive.stopMotor();
    for (int i = 0; i<motors.length; i++){
      setWheelSpeed(i, 0.0);
    }
  }

  // #region getter methods
  public boolean getIsFieldOriented() {
    return isFieldOriented;
  }

  public double getHeadingDegrees() {
    double gyroAngle = gyro.getAngle() - gyroOffset;
    double gyroSign = isGyroHeadingInverted ? -1.0 : 1.0;
    return Math.IEEEremainder(gyroSign * gyroAngle, 360);
}

  public double getPitch() {
    return gyro.getPitch(); // deg
  }

  public double getRoll() {
    return gyro.getRoll(); // deg
  }

  public double getPitchVelocity() {
    return gyro.getRawGyroX(); //TODO: MAY BE getRawGyroY based on gyro mounting
  }

  // #endregion

  @Override
  public void periodic() {
    //gyro
    if (!gyro.isConnected()) {
      if (isFieldOriented) {
        isFieldOriented = false; 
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
    builder.addBooleanProperty("Gyro/Is Heading Inverted",() -> isGyroHeadingInverted,(value) -> isGyroHeadingInverted = value);
    // PID
    builder.addDoubleProperty("PID/kP Value",() -> kP, (value) -> kP = value);
    builder.addDoubleProperty("PID/kI Value",() -> kI, (value) -> kI = value);
    builder.addDoubleProperty("PID/kD Value",() -> kD, (value) -> kD = value);
    builder.addBooleanProperty("PID/PID Active", () -> this.isPID, (value) -> this.isPID = value);
  // #endregion
  }
}