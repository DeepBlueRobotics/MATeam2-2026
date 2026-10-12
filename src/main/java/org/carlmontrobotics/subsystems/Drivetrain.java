// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj.drive.MecanumDrive;

import java.util.function.DoubleSupplier;

import org.carlmontrobotics.Constants.DrivetrainC;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.MathUtil;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  MecanumDrive mecanumDrivePID;
  MecanumDrive mecanumDrive;
  SparkBase frontLeftMotor;
  SparkBase frontRightMotor;
  SparkBase backLeftMotor;
  SparkBase backRightMotor;
  private SparkBaseConfig frontLeftConfig;
  private SparkBaseConfig frontRightConfig;
  private SparkBaseConfig backLeftConfig;
  private SparkBaseConfig backRightConfig;
  private SparkClosedLoopController frontLeftPIDController;
  private SparkClosedLoopController frontRightPIDController;
  private SparkClosedLoopController backLeftPIDController;
  private SparkClosedLoopController backRightPIDController;
  private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
  Boolean slowDrive = false;
  Boolean babyMode = false;
  Boolean PID = true;
  public Drivetrain() {
    configureMotors();
    frontLeftMotor = MotorControllerFactory.createSpark(DrivetrainC.FRONT_LEFT_ID, DrivetrainC.FRONT_LEFT_TYPE, frontLeftConfig);
    frontRightMotor = MotorControllerFactory.createSpark(DrivetrainC.FRONT_RIGHT_ID, DrivetrainC.FRONT_RIGHT_TYPE, frontRightConfig);
    backLeftMotor = MotorControllerFactory.createSpark(DrivetrainC.BACK_LEFT_ID, DrivetrainC.BACK_LEFT_TYPE, backLeftConfig);
    backRightMotor = MotorControllerFactory.createSpark(DrivetrainC.BACK_RIGHT_ID, DrivetrainC.BACK_RIGHT_TYPE, backRightConfig);
    mecanumDrivePID = new MecanumDrive(
      this::setRPMFrontLeft,
      this::setRPMFrontRight,
      this::setRPMBackLeft,
      this::setRPMBackRight
    );
    mecanumDrive = new MecanumDrive(
      frontLeftMotor::set,
      frontRightMotor::set,
      backLeftMotor::set,
      backRightMotor::set
    );
  }
  private void configureMotors(){
    //TODO: check if inverting certain motors is beneficial
    frontLeftConfig = MotorControllerFactory.sparkConfig(DrivetrainC.FRONT_LEFT_TYPE);
    frontLeftConfig.inverted(false);
    frontLeftConfig.closedLoop.pid(DrivetrainC.kP_FRONT_LEFT, DrivetrainC.kI_FRONT_LEFT, DrivetrainC.kD_FRONT_LEFT);

    frontRightConfig = MotorControllerFactory.sparkConfig(DrivetrainC.FRONT_RIGHT_TYPE);
    frontRightConfig.inverted(false);
    frontRightConfig.closedLoop.pid(DrivetrainC.kP_FRONT_RIGHT, DrivetrainC.kI_FRONT_RIGHT, DrivetrainC.kD_FRONT_RIGHT);

    backLeftConfig = MotorControllerFactory.sparkConfig(DrivetrainC.BACK_LEFT_TYPE);
    backLeftConfig.inverted(false);
    backLeftConfig.closedLoop.pid(DrivetrainC.kP_BACK_LEFT, DrivetrainC.kI_BACK_LEFT, DrivetrainC.kD_BACK_LEFT);

    backRightConfig = MotorControllerFactory.sparkConfig(DrivetrainC.BACK_RIGHT_TYPE);
    backRightConfig.inverted(false);
    backRightConfig.closedLoop.pid(DrivetrainC.kP_BACK_RIGHT, DrivetrainC.kI_BACK_RIGHT, DrivetrainC.kD_BACK_RIGHT);

    frontLeftPIDController = frontLeftMotor.getClosedLoopController();
    frontRightPIDController = frontRightMotor.getClosedLoopController();
    backLeftPIDController = backRightMotor.getClosedLoopController();
    backRightPIDController = backRightMotor.getClosedLoopController();
  }
  public void oldMecanumDrive(double forward, double strafe, double rotation){
      double topLeftSpeed = forward + strafe + rotation;
      double topRightSpeed = forward - strafe - rotation;
      double bottomLeftSpeed = forward - strafe + rotation;
      double bottomRightSpeed = forward + strafe - rotation;
      frontLeftMotor.set(MathUtil.clamp(topLeftSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
      frontRightMotor.set(MathUtil.clamp(topRightSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
      backLeftMotor.set(MathUtil.clamp(bottomLeftSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
      backRightMotor.set(MathUtil.clamp(bottomRightSpeed, -1.0, 1.0) * DrivetrainC.MOTOR_SLOWDOWN);
  }
  public void setRPMFrontLeft(double setpoint){
    frontLeftPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMFrontRight(double setpoint){
    frontRightPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMBackLeft(double setpoint){
    backLeftPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMBackRight(double setpoint){
    backRightPIDController.setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void mecanumDriveCartesian(double forward, double strafe, double rotate){
    if (babyMode) {
      forward = forward * DrivetrainC.BABY_MODE_SLOWDOWN;
      strafe = strafe * DrivetrainC.BABY_MODE_SLOWDOWN;
      rotate = rotate * DrivetrainC.BABY_MODE_SLOWDOWN;
    }
    if (slowDrive) {
      forward = forward * DrivetrainC.SLOW_DRIVE_SLOWDOWN;
      strafe = strafe * DrivetrainC.SLOW_DRIVE_SLOWDOWN;
      rotate = rotate * DrivetrainC.SLOW_DRIVE_SLOWDOWN;
    } else {
      forward = forward * DrivetrainC.MOTOR_SLOWDOWN;
      strafe = strafe * DrivetrainC.MOTOR_SLOWDOWN;
      rotate = rotate * DrivetrainC.MOTOR_SLOWDOWN;
    }
    if (PID) {
      mecanumDrivePID.driveCartesian(forward, strafe, rotate, gyro.getRotation2d());
    } else {
      mecanumDrive.driveCartesian(forward, strafe, rotate, gyro.getRotation2d());
    }
  }
  public void toggleSlowDrive(){
    slowDrive = !slowDrive;
  }
  public Boolean getSlowDrive(){
    return slowDrive;
  }
  public Boolean getPID(){
    return PID;
  }
  public Boolean getBabyMode(){
    return babyMode;
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
