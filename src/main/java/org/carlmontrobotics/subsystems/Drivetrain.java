// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.subsystems;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import static org.carlmontrobotics.Constants.DrivetrainC.*;
import static org.carlmontrobotics.Constants.AutonC.*;
import org.carlmontrobotics.lib199.MotorControllerFactory;
import org.carlmontrobotics.lib199.vendorLibs.Elastic;
import org.carlmontrobotics.lib199.vendorLibs.Elastic.Notification;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveOdometry;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
  /** Creates a new Drivetrain. */
  //gyro
  private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
  //motors
  private MecanumDrive mecanumDrive;
  private SparkBase[] motors = new SparkBase[4];
  private SparkBaseConfig[] configs = new SparkBaseConfig[4];
  private RelativeEncoder[] motorEncoders = new RelativeEncoder[4];
  private SparkClosedLoopController[] PIDControllers = new SparkClosedLoopController[4];
  //Configs
  private Boolean isBabyMode = false;
  private Boolean isPID = false;
  private Boolean isFieldOriented = true;
  //kinematics and odometry
  private MecanumDriveKinematics kinematics;
  private MecanumDriveOdometry odometry;
  private Pose2d robotPose = new Pose2d();
  public Drivetrain() {
    calibrateGyro();
    configureMotors();
    configureKinematics();
    odometry = new MecanumDriveOdometry(
      kinematics,
      gyro.getRotation2d(), 
      new MecanumDriveWheelPositions(
        motorEncoders[0].getPosition(),
        motorEncoders[1].getPosition(),
        motorEncoders[2].getPosition(),
        motorEncoders[3].getPosition()),
      robotPose);
    if (isPID){
      mecanumDrive = new MecanumDrive(
        this::setRPMFrontLeft,
        this::setRPMBackLeft,
        this::setRPMFrontRight,
        this::setRPMBackRight
      );} else {
      mecanumDrive = new MecanumDrive(
        motors[0]::set,
        motors[1]::set,
        motors[2]::set,
        motors[3]::set
    );}
  }
  // #region init methods
  private void configureMotors(){
    for (int i = 0; i < 4; i++) {
      configs[i] = MotorControllerFactory.sparkConfig(DRIVE_MOTOR_TYPE);
      configs[i].inverted(INVERTED[i]);
      if (isPID){
        configs[i].encoder.velocityConversionFactor(WHEEL_DIAMETER_METERS * Math.PI * GEAR_RATIO / 60);
        configs[i].encoder.positionConversionFactor(WHEEL_DIAMETER_METERS * Math.PI * GEAR_RATIO);
        configs[i].closedLoop.pid(kP[i], kI[i], kD[i]);
        configs[i].closedLoop.maxMotion.maxAcceleration(MAX_ACCEL);
        configs[i].closedLoop.feedForward.kS(kS[i]);
      }
      motors[i] = MotorControllerFactory.createSpark(DRIVE_MOTOR_IDS[i], DRIVE_MOTOR_TYPE, configs[i]);
      motorEncoders[i] = motors[i].getEncoder();
      PIDControllers[i] = motors[i].getClosedLoopController();
    }
  }
  private void calibrateGyro(){
    double startTimestamp = Timer.getFPGATimestamp();
    double runTime = startTimestamp;
    while (gyro.isCalibrating() && runTime < 10){
      runTime = Timer.getFPGATimestamp() - startTimestamp;
      try {
        Thread.sleep(1000);
      } catch(InterruptedException e) {
        e.printStackTrace();
      }
      System.out.println("Gyro is calibrating so you have to wait");
    }
    gyro.reset();
    System.out.println("NavX-MXP firmware version: " + gyro.getFirmwareVersion());
  }
  private void configureKinematics(){
    Translation2d frontLeftPosition = new Translation2d(WHEEL_POSITIONS_X[0], WHEEL_POSITIONS_Y[0]);
    Translation2d backLeftPosition = new Translation2d(WHEEL_POSITIONS_X[1], WHEEL_POSITIONS_Y[1]);
    Translation2d frontRightPosition = new Translation2d(WHEEL_POSITIONS_X[2], WHEEL_POSITIONS_Y[2]);
    Translation2d backRightPosition = new Translation2d(WHEEL_POSITIONS_X[3], WHEEL_POSITIONS_Y[3]);
    kinematics = new MecanumDriveKinematics(frontLeftPosition, backLeftPosition, frontRightPosition, backRightPosition);
  }
 //#endregion
 // #region getter, setter and drive
  private void setRPMFrontLeft(double setpoint){
    PIDControllers[0].setSetpoint(setpoint, ControlType.kMAXMotionVelocityControl);
  }
  private void setRPMBackLeft(double setpoint){
    PIDControllers[1].setSetpoint(setpoint, ControlType.kMAXMotionVelocityControl);
  }
  private void setRPMFrontRight(double setpoint){
    PIDControllers[2].setSetpoint(setpoint, ControlType.kMAXMotionVelocityControl);
  }
  private void setRPMBackRight(double setpoint){
    PIDControllers[3].setSetpoint(setpoint, ControlType.kMAXMotionVelocityControl);
  }
  public void drive(double forward, double swerve, double rotate){
    mecanumDrive.driveCartesian(forward, swerve, rotate, isFieldOriented ? gyro.getRotation2d().unaryMinus(): new Rotation2d());
  }
  public void stop(){
    if (isPID){
      for (SparkClosedLoopController motor:PIDControllers){
        motor.setSetpoint(0, ControlType.kMAXMotionVelocityControl);
      }
    } else {
      for (SparkBase motor:motors){
        motor.set(0);
      }
    }
  }
  public void resetZeroAngle(){
    gyro.zeroYaw();
  }
  // getter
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
  public Boolean getIsFieldOriented(){
    return isFieldOriented;
  }
  public void setIsFieldOriented(boolean newFieldOriented){
    isFieldOriented = newFieldOriented;
  }
  public Pose2d getPose2d(){
    return robotPose;
  }
  public Rotation2d getGyroAngle(){
    return gyro.getRotation2d();
  }
  public double getSpeed(){
    double xSpeed = Math.abs(gyro.getVelocityX());
    double ySpeed = Math.abs(gyro.getVelocityY());
    return Math.hypot(xSpeed, ySpeed);
  }
  @Override
  public void initSendable(SendableBuilder builder){
    super.initSendable(builder);
    builder.setSmartDashboardType("Mecanum Drivetrain");
    builder.addBooleanProperty("isPID", () ->this.getIsPID(), this::setPID);
    builder.addBooleanProperty("isBabyMode", ()->this.getIsBabyMode(), this::setBabyMode);
    builder.addBooleanProperty("isFieldOriented", ()->this.getIsFieldOriented(), this::setIsFieldOriented);
    builder.addDoubleProperty("Front Left motor speed m/s", () -> motorEncoders[0].getVelocity(), null);
    builder.addDoubleProperty("Front Right motor speed m/s", () -> motorEncoders[1].getVelocity(), null);
    builder.addDoubleProperty("Back Left motor speed m/s", () -> motorEncoders[2].getVelocity(), null);
    builder.addDoubleProperty("Back Right motor speed m/s", () -> motorEncoders[3].getVelocity(), null);
    builder.addDoubleProperty("Direction(Yaw) degrees", () -> (gyro.getYaw()) * -1, null);
    builder.addDoubleProperty("Turn speed degrees/s", () -> gyro.getRate(), null);
    builder.addDoubleProperty("Speed in m/s", () -> this.getSpeed(), null);
    builder.addDoubleProperty("XSpeed in m/s", () -> Math.abs(gyro.getVelocityX()), null);
    builder.addDoubleProperty("YSpeed in m/s", () -> Math.abs(gyro.getVelocityY()), null);
  }
  // #endregion
  // #region other commands
  private double gyroErrorCounter = 0;
  private Elastic.Notification notification = new Elastic.Notification();
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    if (!gyro.isConnected()){
      if (Timer.getFPGATimestamp() - gyroErrorCounter > 5) {
        Elastic.sendNotification(notification.withLevel(Elastic.NotificationLevel.ERROR)
                                            .withDisplaySeconds(5)
                                            .withTitle("GYRO")
                                            .withDescription("The NavX Gyro is currently disconnected while driving in field oriented"));
        gyroErrorCounter = Timer.getFPGATimestamp();
      }
    }
    MecanumDriveWheelPositions positions = new MecanumDriveWheelPositions(
      motorEncoders[0].getPosition(),
      motorEncoders[1].getPosition(),
      motorEncoders[2].getPosition(),
      motorEncoders[3].getPosition()
    );
    Rotation2d gyroAngle = gyro.getRotation2d();
    robotPose = odometry.update(gyroAngle, positions);
  };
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
}