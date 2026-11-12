// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands.auton;

import org.carlmontrobotics.Constants.Auton;
import org.carlmontrobotics.Constants.ConveyorC;
import org.carlmontrobotics.subsystems.Conveyor;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutonConveyor extends Command {
  /** Creates a new AutonConveyor. */
  Conveyor conveyor;
  Timer timer = new Timer();
  public AutonConveyor(Conveyor conveyor) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.conveyor = conveyor;
    addRequirements(conveyor);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    timer.restart();
    conveyor.runConveyor(ConveyorC.CONVEYOR_EJECT_SPEED);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {}

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    conveyor.runConveyor(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return timer.get() > Auton.PUT_BLOCK_TIME;
  }
}
