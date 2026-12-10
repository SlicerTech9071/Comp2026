// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.ExpandTest;
import frc.robot.commands.HopperTelop;
import frc.robot.commands.IntakeTeleop;
import frc.robot.commands.ShooterTelop;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.HopperSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import java.util.PrimitiveIterator;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;


/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  

    private final SendableChooser<Command> autoChooser;
  
    // The robot's subsystems
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();
  private final ShooterSubsystem m_shooterSub = new ShooterSubsystem();
  private final HopperSubsystem m_hopperSub = new HopperSubsystem();
  private final IntakeSubsystem m_intakeSub = new IntakeSubsystem();

  // The driver's controller
  CommandXboxController m_driverController = new CommandXboxController(OIConstants.kDriverControllerPort);
  CommandXboxController m_OperatorController = new CommandXboxController(OIConstants.kOperatorControllerPort);

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {

    // NamedCommands.registerCommand("RunFlyWheel", new ShooterTelop(m_shooterSub, ()->0.4).withTimeout(5));
    NamedCommands.registerCommand("RunFlyWheel", new ShooterTelop(m_shooterSub, ()->0.5).withTimeout(3));
    NamedCommands.registerCommand("RunIndexer", new HopperTelop(m_hopperSub, ()->0.5,()->0.3).withTimeout(2.5));

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);

    SmartDashboard.putString("ShooterFlyWheel","LeftTrigger");
    SmartDashboard.putString("Indexer/Belt","RightTrigger");
    SmartDashboard.putString("Intake", "b");
    SmartDashboard.putString("Reverse Indexer", "x");

    SmartDashboard.putNumber("ShooterSpeed", 0.75);
    SmartDashboard.putNumber("IndexerSpeed", 0.75);
    SmartDashboard.putNumber("BeltSpeed", 0.3);

    // Configure the button bindings
    configureButtonBindings();
    configureOperator();

    // Configure default commands
    m_robotDrive.setDefaultCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        new RunCommand(
            () -> m_robotDrive.drive(
                MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband),
                MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband),
                MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband),
                true),
            m_robotDrive));
  }
  private void configureButtonBindings() {
    m_driverController.x().whileTrue(new RunCommand(()->m_robotDrive.zeroHeading(), m_robotDrive));
    m_driverController.a().whileTrue(new RunCommand(()->m_robotDrive.center(), m_robotDrive));
  }

  private void configureOperator() {
    // m_OperatorController.leftTrigger().whileTrue(new ShooterTelop(m_shooterSub,() -> 0.75));
    m_OperatorController.leftTrigger().whileTrue(new ShooterTelop(m_shooterSub,() -> SmartDashboard.getNumber("ShooterSpeed", 0.75)));
    m_OperatorController.rightTrigger().whileTrue(new HopperTelop(m_hopperSub, () -> SmartDashboard.getNumber("IndexerSpeed", 0.75), ()-> SmartDashboard.getNumber("BeltSpeed", 0.3)));
    m_OperatorController.rightBumper().whileTrue(new ExpandTest(m_hopperSub, ()->true));
    m_OperatorController.leftBumper().whileTrue(new ExpandTest(m_hopperSub, ()->false));
    m_OperatorController.b().whileTrue(new IntakeTeleop(m_intakeSub, () -> SmartDashboard.getNumber("IntakeSpeed(0-1)", 0.5)));
    m_OperatorController.x().whileTrue(new HopperTelop(m_hopperSub, ()->-0.5, ()->-0.25));
  }
  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
    //return new RunCommand(() -> m_robotDrive.drive(-0.1, 0.0, 0.0, true), m_robotDrive).withTimeout(0.5);
    // return null;
    }
}
