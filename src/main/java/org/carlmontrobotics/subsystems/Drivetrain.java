// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.util.function.DoubleSupplier;

import static org.carlmontrobotics.Constants.DrivetrainC.*;
import org.carlmontrobotics.lib199.MotorConfig;
import org.carlmontrobotics.lib199.MotorControllerFactory;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  //gyro
  private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
  //non PID
  private MecanumDrive mecanumDrive;
  private SparkBase[] motors = {null, null, null, null};
  private SparkBaseConfig[] configs = {null, null, null, null};
  private RelativeEncoder[] motorEncoders = {null, null, null, null};
  //PID
  private MecanumDrive mecanumDrivePID;
  private SparkBase[] PIDMotors = {null, null, null, null};
  private SparkBaseConfig[] PIDConfigs = {null, null, null, null};
  private SparkClosedLoopController[] PIDControllers = {null, null, null, null};
  private RelativeEncoder[] PIDEncoders = {null, null, null, null};
  //Configs
  private Boolean isBabyMode = false;
  private Boolean isPID = true;
  public Drivetrain() {
    configureMotors();
    SmartDashboard.putData(this);
    mecanumDrivePID = new MecanumDrive(
      this::setRPMFrontLeft,
      this::setRPMFrontRight,
      this::setRPMBackLeft,
      this::setRPMBackRight
    );
    mecanumDrive = new MecanumDrive(
      motors[0]::set,
      motors[1]::set,
      motors[2]::set,
      motors[3]::set
    );
  }
  
  @SuppressWarnings("removal")
  private void configureMotors(){
    //TODO: check if inverting certain motors is beneficial
    for (int i = 0; i < 4; i++) {
      //Non PID
      configs[i] = MotorControllerFactory.sparkConfig(MOTOR_TYPE);
      configs[i].inverted(INVERTED[i]);
      motors[i] = MotorControllerFactory.createSpark(MOTOR_IDS[i], MOTOR_TYPE);
      motors[i].configure(configs[i], ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
      //PID
      PIDConfigs[i] = MotorControllerFactory.sparkConfig(MOTOR_TYPE);
      PIDConfigs[i].encoder.velocityConversionFactor(WHEEL_DIAMETER_METERS * Math.PI * GEAR_RATIO / 60);
      PIDConfigs[i].encoder.positionConversionFactor(WHEEL_DIAMETER_METERS * Math.PI * GEAR_RATIO);
      PIDConfigs[i].closedLoop.pid(kP[i], kI[i], kD[i]);
      PIDConfigs[i].inverted(INVERTED[i]);
      PIDMotors[i] = MotorControllerFactory.createSpark(MOTOR_IDS[i], MOTOR_TYPE);
      PIDMotors[i].configure(PIDConfigs[i], ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
      PIDControllers[i] = PIDMotors[i].getClosedLoopController();
      //encoders
      motorEncoders[i] = motors[i].getEncoder();
      PIDEncoders[i] = PIDMotors[i].getEncoder();
    }
  }
  /* public void oldMecanumDrive(double forward, double strafe, double rotation){
      double topLeftSpeed = forward + strafe + rotation;
      double topRightSpeed = forward - strafe - rotation;
      double bottomLeftSpeed = forward - strafe + rotation;
      double bottomRightSpeed = forward + strafe - rotation;
      motors[0].set(MathUtil.clamp(topLeftSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
      motors[1].set(MathUtil.clamp(topRightSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
      motors[2].set(MathUtil.clamp(bottomLeftSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
      motors[3].set(MathUtil.clamp(bottomRightSpeed, -1.0, 1.0) * MOTOR_SLOWDOWN);
  } */
  public void setRPMFrontLeft(double setpoint){
    PIDControllers[0].setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMFrontRight(double setpoint){
    PIDControllers[1].setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMBackLeft(double setpoint){
    PIDControllers[2].setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void setRPMBackRight(double setpoint){
    PIDControllers[3].setSetpoint(setpoint, ControlType.kVelocity);
  }
  public void mecanumDriveCartesian(double forward, double swerve, double rotate, Boolean slowDrive){
    if (isBabyMode) {
      forward = forward * BABY_MODE_SLOWDOWN;
      swerve = swerve * BABY_MODE_SLOWDOWN;
      rotate = rotate * BABY_MODE_SLOWDOWN;
    }
    if (slowDrive) {
      forward = forward * SLOW_DRIVE_SLOWDOWN;
      swerve = swerve * SLOW_DRIVE_SLOWDOWN;
      rotate = rotate * SLOW_DRIVE_SLOWDOWN;
    }
    if (isPID) {
      mecanumDrivePID.driveCartesian(forward, swerve, rotate, gyro.getRotation2d());
    } else {
      mecanumDrive.driveCartesian(forward, swerve, rotate, gyro.getRotation2d());
    }
  }
  public Boolean getIsPID(){
    return isPID;
  }
  public void setPID(boolean newPID){
    isPID = newPID;
  }
  public Boolean getIsBabyMode(){
    return isBabyMode;
  }
  public void setBabyMode(boolean newBabyMode){
    isBabyMode = newBabyMode;
  }
  public void stop(){
    if (isPID){
      for (SparkClosedLoopController motor:PIDControllers){
        motor.setSetpoint(0, ControlType.kVelocity);
      }
    } else {
      for (SparkBase motor:motors){
        motor.set(0);
      }
    }
  }
  public double getSpeed(){
    double xSpeed = Math.abs(gyro.getVelocityX());
    double ySpeed = Math.abs(gyro.getVelocityY());
    return Math.sqrt(Math.pow(xSpeed, 2) + Math.pow(ySpeed, 2));
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  @Override
  public void initSendable(SendableBuilder builder){
    super.initSendable(builder);
    builder.setSmartDashboardType("Mecanum Drivetrain");
    builder.addBooleanProperty("isPID", () ->this.getIsPID(), this::setPID);
    builder.addBooleanProperty("isBabyMode", ()->this.getIsBabyMode(), this::setBabyMode);
    if (isPID){
      builder.addDoubleProperty("Front Left motor speed", () -> PIDEncoders[0].getVelocity(), null);
      builder.addDoubleProperty("Front Right motor speed", () -> PIDEncoders[1].getVelocity(), null);
      builder.addDoubleProperty("Back Left motor speed", () -> PIDEncoders[2].getVelocity(), null);
      builder.addDoubleProperty("Back Right motor speed", () -> PIDEncoders[3].getVelocity(), null);
    } else {
      builder.addDoubleProperty("Front Left motor speed", () -> motorEncoders[0].getVelocity(), null);
      builder.addDoubleProperty("Front Right motor speed", () -> motorEncoders[1].getVelocity(), null);
      builder.addDoubleProperty("Back Left motor speed", () -> motorEncoders[2].getVelocity(), null);
      builder.addDoubleProperty("Back Right motor speed", () -> motorEncoders[3].getVelocity(), null);
    builder.addDoubleProperty("Direction(Yaw)", () -> gyro.getYaw(), null);
    builder.addDoubleProperty("Turn speed", () -> gyro.getRate(), null);
    builder.addDoubleProperty("Speed in m/s", () -> this.getSpeed(), null);
    builder.addDoubleProperty("XSpeed in m/s", () -> gyro.getVelocityX(), null);
    builder.addDoubleProperty("YSpeed in m/s", () -> gyro.getVelocityY(), null);
    }
  }
}