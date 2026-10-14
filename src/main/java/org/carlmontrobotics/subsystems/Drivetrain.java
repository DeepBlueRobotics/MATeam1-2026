package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.carlmontrobotics.Constants.DrivetrainC.*;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.math.geometry.Rotation2d;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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
    SparkMaxConfig leftConfig;
    SparkMaxConfig rightConfig;

  public Drivetrain() {
       
    frontLeft = MotorControllerFactory.createSpark(FRONT_LEFT_MOTOR_ID, MotorConfig.NEO);
    backLeft = MotorControllerFactory.createSpark(BACK_LEFT_MOTOR_ID, MotorConfig.NEO);
    frontRight = MotorControllerFactory.createSpark(FRONT_RIGHT_MOTOR_ID, MotorConfig.NEO);
    backRight = MotorControllerFactory.createSpark(BACK_RIGHT_MOTOR_ID, MotorConfig.NEO);

    // Right side motors usually need to be inverted for Mecanum
    leftConfig = new SparkMaxConfig();
    leftConfig.inverted(false);
    
    rightConfig = new SparkMaxConfig();
    rightConfig.apply(leftConfig); 
    rightConfig.inverted(true);   

    frontLeft.configure(leftConfig);
    backLeft.configure(leftConfig);
    frontRight.configure(rightConfig);
    backRight.configure(rightConfig);
  
    mecanumDrive = new MecanumDrive(
    frontLeft::set, 
    backLeft::set,   
    frontRight::set, 
    backRight::set
    );

    gyro = new AHRS(NavXComType.kMXP_SPI);
    zeroGyroHeading();
  }

  public void drive(double xSpeed, double ySpeed, double zRotation, boolean fieldOriented) {
    if (fieldOriented) {
        mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, gyro.getRotation2d());
    } else {
        mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, Rotation2d.kZero);
    }
  }

  public void zeroGyroHeading() {
    gyro.reset();
  }
  public double getHeadingDegrees() {
        return -gyro.getAngle();
    }

  @Override
  public void periodic() {
    boolean mode = SmartDashboard.getBoolean("Field Oriented", true);
    SmartDashboard.putBoolean("Drivetrain/Field Oriented", mode);
    SmartDashboard.putNumber("Drivetrain/Gyro Angle (Degrees)", getHeadingDegrees());
  }
}