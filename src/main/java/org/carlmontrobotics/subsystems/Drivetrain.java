package org.carlmontrobotics.subsystems;

// wpilib
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.carlmontrobotics.Constants; 
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

// lib199
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

// rev
import com.revrobotics.spark.SparkBase;

// gyro / navx dependencies
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.wpilibj.SPI;

public class Drivetrain extends SubsystemBase{
    
    private SparkBase frontLeft;
    private SparkBase backLeft;
    private SparkBase frontRight;
    private SparkBase backRight;

    private MecanumDrive mecanumDrive;

    private final AHRS gyro;
    private boolean isFieldOriented; 

    private final SparkMaxConfig leftConfig;
    private final SparkMaxConfig rightConfig;

    private double speedMultiplier = 1.0;

  public Drivetrain() {

    frontLeft = MotorControllerFactory.createSpark(Constants.DrivetrainC.FRONT_LEFT_MOTOR_ID,MotorConfig.NEO);
    backLeft = MotorControllerFactory.createSpark(Constants.DrivetrainC.BACK_LEFT_MOTOR_ID,MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(Constants.DrivetrainC.FRONT_RIGHT_MOTOR_ID,MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(Constants.DrivetrainC.BACK_RIGHT_MOTOR_ID,MotorConfig.NEO);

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

    isFieldOriented = true;
    gyro = new AHRS(NavXComType.kMXP_SPI);
    zeroGyroHeading();

    SmartDashboard.setDefaultBoolean("Drivetrain/Field Oriented", true);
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
      mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, gyro.getRotation2d());
    } else {
      mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, new Rotation2d());
    }
  }   

  public void changeMode() {
    isFieldOriented = !isFieldOriented;
  }
  public void zeroGyroHeading() {
    gyro.reset();
  }
  public void slowMode(boolean active) {
    if (active) {
      speedMultiplier = 0.5;
    } else {
      speedMultiplier = 1.0;
    } 
  }
  public boolean getIsFieldOriented() {
    return isFieldOriented;
  }
  public double getHeadingDegrees() {
    return -gyro.getAngle();
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Drivetrain/Field Oriented", isFieldOriented);
    SmartDashboard.putNumber("Drivetrain/Gyro Angle (Degrees)", getHeadingDegrees());
  }
}
