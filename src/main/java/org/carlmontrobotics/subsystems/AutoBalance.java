package org.carlmontrobotics.subsystems;

// wpilib
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.carlmontrobotics.Constants; 
import edu.wpi.first.wpilibj.drive.MecanumDrive;

// math
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

import edu.wpi.first.util.sendable.SendableBuilder;

// lib199
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

// rev
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

public class AutoBalance extends SubsystemBase{
    
    private SparkBase frontLeft;
    private SparkBase backLeft;
    private SparkBase frontRight;
    private SparkBase backRight;

    private final SparkMaxConfig leftConfig;
    private final SparkMaxConfig rightConfig;

    private MecanumDrive mecanumDrive;

    private boolean isFieldOriented; 

    private double speedMultiplier;
    private final AHRS gyro;
    private double gyroOffset;

    private final TrapezoidProfile.Constraints m_balanceConstraints = new TrapezoidProfile.Constraints(35.0, 45.0);
    private final ProfiledPIDController m_balancePID = new ProfiledPIDController(0.025, 0.0, 0.003, m_balanceConstraints);
    private final double kFlatAngleTolerance = 2.5; 
    private final double kRampPitchThreshold = 10.0;

  public AutoBalance() {

    frontLeft = MotorControllerFactory.createSpark(Constants.AutoBalanceC.FRONT_LEFT_MOTOR_ID, Config.NEO);
    backLeft = MotorControllerFactory.createSpark(Constants.AutoBalanceC.BACK_LEFT_MOTOR_ID, MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(Constants.AutoBalanceC.FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(Constants.AutoBalanceC.BACK_RIGHT_MOTOR_ID, MotorConfig.NEO);

    rightConfig = new SparkMaxConfig();
    rightConfig.inverted(true);
    leftConfig = new SparkMaxConfig();
    leftConfig.inverted(false);

    applyConfig(leftConfig, frontLeft, backLeft);
    applyConfig(rightConfig, frontRight, backRight);

    mecanumDrive = new MecanumDrive(
    frontLeft::set, 
    backLeft::set,   
    frontRight::set, 
    backRight::set
    );

    speedMultiplier = 1.0;
    isFieldOriented = true;
    gyro = new AHRS(NavXComType.kMXP_SPI);
    gyroOffset = 0.0;

    zeroGyroHeading();

    m_balancePID.setGoal(0.0);
    m_balancePID.setTolerance(kFlatAngleTolerance);
  }
  private void applyConfig(SparkMaxConfig config, SparkBase... motors){

    config.idleMode(IdleMode.kBrake);
    
    for (SparkBase motor : motors) {
        motor.configure(config, SparkBase.ResetMode.kResetSafeParameters, SparkBase.PersistMode.kPersistParameters);
    }
  }
  
  public void drive(double xSpeed, double ySpeed, double zRotation) {
    xSpeed *= speedMultiplier;
    ySpeed *= speedMultiplier;
    zRotation *= speedMultiplier;
      
    if (isFieldOriented) {
      mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, Rotation2d.fromDegrees(getHeadingDegrees()));
    } else {
      mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, new Rotation2d());
    }
  }  

  public void autoBalance() {
    double currentPitch = gyro.getPitch(); 
    double outputXSpeed = 0.0;
    if (Math.abs(currentPitch) > kFlatAngleTolerance) {
        outputXSpeed = m_balancePID.calculate(currentPitch);
        if (Math.abs(currentPitch) > kRampPitchThreshold && Math.abs(outputXSpeed) < 0.25) {
            outputXSpeed = Math.copySign(0.25, outputXSpeed);
        }
        outputXSpeed = Math.copySign(Math.min(Math.abs(outputXSpeed), 0.4), outputXSpeed);
    } 
    else {
        outputXSpeed = 0.0;
    }
    mecanumDrive.driveCartesian(outputXSpeed, 0.0, 0.0, new Rotation2d());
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
  public void slowMode(boolean active) {
    if (active) {
      speedMultiplier = 0.4;
    } else {
      speedMultiplier = 1.0;
    } 
  }
  public boolean getIsFieldOriented() {
    return isFieldOriented;
  }
  public double getHeadingDegrees() {
    return -gyro.getAngle() - gyroOffset;
  }

  @Override
  public void periodic() {
  }
  
  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addBooleanProperty("Field Oriented", this::getIsFieldOriented, this::setIsFieldOriented);
    builder.addDoubleProperty("Gyro Angle (Degrees)", this::getHeadingDegrees, null);
    builder.addDoubleProperty("Gyro Pitch", gyro::getPitch, null);
  }
}
