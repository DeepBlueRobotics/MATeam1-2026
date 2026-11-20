// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;

import org.carlmontrobotics.subsystems.Ramp;
import org.carlmontrobotics.Constants.OI.RampC;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.config.SparkBaseConfig;

public class Ramp extends SubsystemBase {
  /** Creates a new MyRamp. */
  SparkBase rampMotor;
  SparkBaseConfig config;
  RelativeEncoder encoder;
  public Ramp() {
    SparkBaseConfig config = MotorControllerFactory.sparkConfig(RampC.RAMP_MOTOR_TYPE);
    config.encoder.positionConversionFactor(RampC.POSITION_CONVERSION_FACTOR);
    config.inverted(RampC.RAMP_INVERTED);
    config.softLimit.reverseSoftLimit(RampC.REVERSE_MAX_RAMP_ANGLE);
    config.softLimit.reverseSoftLimitEnabled(true);
    config.softLimit.forwardSoftLimit(RampC.FORWARD_MAX_RAMP_ANGLE);
    config.softLimit.forwardSoftLimitEnabled(true);
    config.encoder.velocityConversionFactor(RampC.VELOCITY_CONVERSION_FACTOR);
    /* This is how to convert from rotations to degrees */
    rampMotor = MotorControllerFactory.createSpark(RampC.RAMP_MOTOR_ID, RampC.RAMP_MOTOR_TYPE, config);
    encoder = rampMotor.getEncoder();
    encoder.setPosition(0);
    
  }
  
  public void moveRamp(double speed){
    rampMotor.set(speed);
  }
  public double getPosition() {
    return encoder.getPosition();
  }
  public double getVelocity() {
    return encoder.getVelocity();
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }


  @Override
  public void initSendable(SendableBuilder builder){
    super.initSendable(builder);
    builder.setSmartDashboardType("Ramp");
    builder.addDoubleProperty("ramp angle: ", () -> getPosition(),null);
    builder.addDoubleProperty("velocity: ", () -> getVelocity(), null);


    }
}
