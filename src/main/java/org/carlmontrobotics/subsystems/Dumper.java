// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;

import org.carlmontrobotics.subsystems.Dumper;
import static org.carlmontrobotics.Constants.OI.DumperC.*;
import org.carlmontrobotics.lib199.MotorControllerFactory;

public class Dumper extends SubsystemBase {
  private final SparkBase dumperMotor;
  private final SparkBaseConfig sparkBaseConfig;
  private final RelativeEncoder encoder;

  public Dumper() {
    sparkBaseConfig = MotorControllerFactory.sparkConfig(DUMPER_MOTOR_TYPE);
    sparkBaseConfig
      .idleMode(IdleMode.kBrake)
      .encoder.positionConversionFactor(360.0 / DUMPER_GEAR_RATIO);
    dumperMotor = MotorControllerFactory.createSpark(DUMPER_MOTOR, DUMPER_MOTOR_TYPE, sparkBaseConfig);
    encoder = dumperMotor.getEncoder();
    encoder.setPosition(MIN_ANGLE_DEG);
  }
  
  public void move(double speed){
    double angle = getAngle();
    if (speed > 0 && angle >= MAX_ANGLE_DEG) {
      dumperMotor.stopMotor();
    } else if (speed < 0 && angle <= MIN_ANGLE_DEG) {
      dumperMotor.stopMotor();
    } else {
      dumperMotor.set(speed);
    }
  }

  public double getAngle() {
    return encoder.getPosition(); //deg
  }

  @Override
  public void periodic() {
  if (dumperMotor.get() < 0 && getAngle() <= MIN_ANGLE_DEG) {
    dumperMotor.stopMotor();
  }
  }
}
