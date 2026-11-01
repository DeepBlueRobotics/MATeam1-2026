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
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

public class Drivetrain extends SubsystemBase{

    int[] motorIDs = {
      FRONT_LEFT_MOTOR_ID,  // FL
      BACK_LEFT_MOTOR_ID,   // BL
      FRONT_RIGHT_MOTOR_ID, // FR
      BACK_RIGHT_MOTOR_ID   // BR
    };

    // hardware
    private final SparkBase[] motors = new SparkBase[4];
    private final RelativeEncoder[] encoders = new RelativeEncoder[4];
    private final SparkClosedLoopController[] pidControllers = new SparkClosedLoopController[4];
    private final ProfiledPIDController thetaController;
    private final HolonomicDriveController controller;
    private final PIDController[] translationControllers = new PIDController[2];
    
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
    private final SparkBaseConfig leftConfig;
    private final SparkBaseConfig rightConfig;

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
    System.out.println("Field oriented mode: " + isFieldOriented);
    gyro.reset();
    zeroGyroHeading(); 
    
    // #endregion

    // config
    leftConfig = MotorControllerFactory.sparkConfig(DT_MOTOR_CONFIG)
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    leftConfig.closedLoop.pid(kP, kI, kD);

    rightConfig = MotorControllerFactory.sparkConfig(DT_MOTOR_CONFIG)
      .inverted(false)
      .idleMode(IdleMode.kBrake);
    rightConfig.closedLoop.apply(leftConfig.closedLoop);

    applyEncoderConfig(leftConfig, rightConfig);
  
    // initialize motors, encoders, PID
    for (int i = 0; i < motors.length; i++) {
      motors[i] = MotorControllerFactory.createSpark(motorIDs[i], DT_MOTOR_CONFIG);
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
    translationControllers[X] = new PIDController(kP_TRANSLATION, kI_TRANSLATION, kD_TRANSLATION); 
    translationControllers[Y] = new PIDController(kP_TRANSLATION, kI_TRANSLATION, kD_TRANSLATION);
    
    controller = new HolonomicDriveController(
        translationControllers[X], 
        translationControllers[Y], 
        thetaController
    );
    
    applyMotorConfig(leftConfig, motors[FL], motors[BL]);
    applyMotorConfig(rightConfig, motors[FR], motors[BR]);

    // kinematics, odometry, etc
    kinematics = configureKinematics(WHEEL_BASE, TRACK_WIDTH);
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

    if (isPID){
      if (isFieldOriented) {
        targetChassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
          xMetersPerSecond, yMetersPerSecond, zRadiansPerSecond, Rotation2d.fromDegrees(getHeadingDegrees())
        );
      } else {
        targetChassisSpeeds = new ChassisSpeeds(xMetersPerSecond, yMetersPerSecond, zRadiansPerSecond);
      }

      MecanumDriveWheelSpeeds wheelSpeeds = kinematics.toWheelSpeeds(targetChassisSpeeds);
      wheelSpeeds.desaturate(MAX_SPEED_MPS);
      pidControllers[FL].setSetpoint(wheelSpeeds.frontLeftMetersPerSecond, SparkBase.ControlType.kVelocity);
      pidControllers[FR].setSetpoint(wheelSpeeds.frontRightMetersPerSecond, SparkBase.ControlType.kVelocity);
      pidControllers[BL].setSetpoint(wheelSpeeds.rearLeftMetersPerSecond, SparkBase.ControlType.kVelocity);
      pidControllers[BR].setSetpoint(wheelSpeeds.rearRightMetersPerSecond, SparkBase.ControlType.kVelocity);
      
    } else {
        if (isFieldOriented) {
          mecanumDrive.driveCartesian(
            forward, 
            strafe, 
            rotate, 
            Rotation2d.fromDegrees(getHeadingDegrees())
        );
        } else {
          mecanumDrive.driveCartesian(forward, strafe, rotate, new Rotation2d());
        }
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
        currentPosition.getRotation() // Use current robot heading to un-rotate the vector
    );
    
    MecanumDriveWheelSpeeds wheelSpeeds = kinematics.toWheelSpeeds(targetChassisSpeeds);
    wheelSpeeds.desaturate(MAX_SPEED_MPS);
    
    pidControllers[FL].setSetpoint(wheelSpeeds.frontLeftMetersPerSecond, SparkBase.ControlType.kVelocity);
    pidControllers[FR].setSetpoint(wheelSpeeds.frontRightMetersPerSecond, SparkBase.ControlType.kVelocity);
    pidControllers[BL].setSetpoint(wheelSpeeds.rearLeftMetersPerSecond, SparkBase.ControlType.kVelocity);
    pidControllers[BR].setSetpoint(wheelSpeeds.rearRightMetersPerSecond, SparkBase.ControlType.kVelocity);
  }
   
  private void applyMotorConfig(SparkBaseConfig config, SparkBase... motors){
      for (SparkBase motor : motors) {
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      }
  } 

  private void applyEncoderConfig(SparkBaseConfig... configs) {
    for (SparkBaseConfig config : configs) {
      config.encoder.positionConversionFactor(POSITION_CONVERSION_FACTOR);
      config.encoder.velocityConversionFactor(VELOCITY_CONVERSION_FACTOR);
    }
  }

  private MecanumDriveKinematics configureKinematics(double x, double y) {
    return new MecanumDriveKinematics(
        new Translation2d(x / 2.0, y / 2.0),   // Front Left
        new Translation2d(x / 2.0, -y / 2.0),  // Front Right
        new Translation2d(-x / 2.0, y / 2.0),  // Back Left
        new Translation2d(-x / 2.0, -y / 2.0)  // Back Right
    );
  }

  public void changeFieldOriented() {
    this.isFieldOriented = !isFieldOriented;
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
    builder.addBooleanProperty("PID/Is PID Active", () -> this.isPID, (value) -> this.isPID = value);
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
