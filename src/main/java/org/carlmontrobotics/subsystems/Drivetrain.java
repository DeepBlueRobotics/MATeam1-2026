package org.carlmontrobotics.subsystems;

// wpilib
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.carlmontrobotics.Constants; 
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.util.sendable.SendableBuilder;

// lib199
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

// rev
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.wpilibj.SPI;

public class Drivetrain extends SubsystemBase{
    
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

  public Drivetrain() {

    frontLeft = MotorControllerFactory.createSpark(Constants.DrivetrainC.FRONT_LEFT_MOTOR_ID, MotorConfig.NEO);
    backLeft = MotorControllerFactory.createSpark(Constants.DrivetrainC.BACK_LEFT_MOTOR_ID, MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(Constants.DrivetrainC.FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(Constants.DrivetrainC.BACK_RIGHT_MOTOR_ID, MotorConfig.NEO);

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
  }
  private void applyConfig(SparkMaxConfig config, SparkBase... motors){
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
public double getSpeed(){
    double xSpeed = Math.abs(gyro.getVelocityX());
    double ySpeed = Math.abs(gyro.getVelocityY());
    return Math.sqrt(Math.pow(xSpeed, 2) + Math.pow(ySpeed, 2));
}

  @Override
  public void periodic() {
  }
  
  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addBooleanProperty("Field Oriented", this::getIsFieldOriented, this::setIsFieldOriented);
    builder.addDoubleProperty("Gyro Angle (Degrees)", this::getHeadingDegrees, null);
    builder.addDoubleProperty("Speed (m/s)", this::getSpeed, null);
  }
}
