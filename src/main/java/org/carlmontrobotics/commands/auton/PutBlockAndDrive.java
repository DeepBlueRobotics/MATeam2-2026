// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.carlmontrobotics.commands.auton;


import org.carlmontrobotics.subsystems.Conveyor;
import org.carlmontrobotics.subsystems.Drivetrain;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class PutBlockAndDrive extends SequentialCommandGroup {
  /** Creates a new PutBlockAndDrive. */
  Drivetrain drivetrain;
  Conveyor conveyor;
  public PutBlockAndDrive(Drivetrain drivetrain, Conveyor conveyor) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    this.drivetrain = drivetrain;
    this.conveyor = conveyor;
    
    CommandScheduler.getInstance().schedule(new SequentialCommandGroup(new AutonConveyor(conveyor), new AutonDrive(drivetrain)));
    
  }
}
