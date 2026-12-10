// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.List;
import java.util.Optional;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentric;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Limelight;
import frc.robot.subsystems.Limelight.LimelightLocalizationMode;
import frc.robot.subsystems.Loader;
import frc.robot.subsystems.PhotonSight;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Shooter.ShooterVelocity;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.Hood.HoodPosition;
import frc.robot.utility.HubTracker;
import frc.robot.utility.HubTracker.Shift;
import frc.robot.utility.RobotLocalization;
import frc.robot.utility.ShooterStrategyManager;
import frc.robot.utility.FieldLocalization.ShootingLocation;

public class RobotContainer {
    private final Swerve swerve = TunerConstants.createDrivetrain();
    private final Limelight limelight = new Limelight("limelight", LimelightLocalizationMode.ENABLED);

    @Logged(name = "Shooter")
    private final Shooter shooter = new Shooter();

    // @Logged(name = "Hood")
    private final Hood hood = new Hood();

    @Logged(name = "Loader")
    private final Loader loader = new Loader();

    @Logged(name = "Intake")
    private final Intake intake = new Intake();

    @Logged(name = "Indexer")
    private final Indexer indexer = new Indexer();

    @Logged(name = "Hopper")
    private final Hopper hopper = new Hopper();
    public final CommandFactory commandFactory = new CommandFactory(
            hood,
            hopper,
            indexer,
            intake,
            loader,
            shooter);

    public final PhotonSight photonSight = new PhotonSight(swerve::addVisionMeasurement);

    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final ShooterStrategyManager targetManager = new ShooterStrategyManager();
    private final RobotLocalization robotLocalization = new RobotLocalization(List.of(limelight), swerve);

    private final CommandXboxController primary = new CommandXboxController(0);
    private final SlewRateLimiter xLimiter = new SlewRateLimiter(20, -20, 0);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(20, -20, 0);

    private final Telemetry logger = new Telemetry();

    private double timeLeftInShift = 0;
    private Shift shift = Shift.AUTO;
    private Optional<Time> timeOpt;
    private Optional<Shift> shiftOpt;
    private boolean hopperExtended = false;
    private Trigger hopperExtenedTrigger = new Trigger(() -> hopperExtended);

    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    private final Trigger robotIsAligned = new Trigger(() -> targetManager.getTargetingState().isAligned());

    private final Trigger robotInRange = new Trigger(() -> {
        var distance = getTargetDistance();
        return distance >= Units.feetToMeters(5.5) && distance <= Units.feetToMeters(6.5);
    });

    private final FieldCentric drive = new FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final FieldCentricFacingAngle driveWithAngle = new FieldCentricFacingAngle()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    public RobotContainer() {
        configureButtonBindings();
        configureNamedCommands();
        configureAutoCommands();
        swerve.registerTelemetry(logger::telemeterize);
    }

    public Shift getShift() {
        return shift;
    }

    public double getTimeLeftInShift() {
        return timeLeftInShift;
    }

    public void processShiftClock() {
        timeOpt = HubTracker.timeRemainingInCurrentShift();
        if (timeOpt.isPresent()) {
            timeLeftInShift = timeOpt.get().baseUnitMagnitude();
        } else {
            timeLeftInShift = Double.MAX_VALUE;
        }

        shiftOpt = HubTracker.getCurrentShift();
        if (shiftOpt.isPresent()) {
            shift = shiftOpt.get();
        } else {
            shift = Shift.AUTO;
        }
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    public void updateTargetState() {
        targetManager.updateTargetState(
                robotLocalization.getActiveZones(),
                DriverStation.getAlliance().orElse(Alliance.Blue),
                swerve.getState(),
                swerve.getOperatorForwardDirection());
        SmartDashboard.putString("Targeting State", targetManager.getTargetingState().toString());
    }

    public void updateVisionState() {
        robotLocalization.processMegaTag2Measurement();
        robotLocalization.processActiveZone();
    }

    private Rotation2d getRotationToTargetBasedOnZone() {
        return targetManager.getTargetingState().targetAngle();
    }

    private double getVelocityBasedOnTargetDistance() {
        return targetManager.getTargetingState().shooterVelocity();
    }

    private HoodPosition getHoodPositionBasedOnZone() {
        return targetManager.getTargetingState().hoodPosition();
    }

    private double getTargetDistance() {
        return targetManager.getTargetingState().distance();
    }

    private double remapJoystickValue(double value) {
        return (value / Math.abs(value)) * Math.pow(Math.abs(value), 1.5);
    }

    private void configureButtonBindings() {
        swerve.setDefaultCommand(
                swerve.applyRequest(() -> drive
                        .withVelocityX(yLimiter.calculate(-primary.getLeftY() * MaxSpeed))
                        .withVelocityY(xLimiter.calculate(-primary.getLeftX() * MaxSpeed))
                        .withRotationalRate(-primary.getRightX() * MaxAngularRate))
                        .withName("Field centric"));

        primary.start().onTrue(swerve.runOnce(() -> swerve.seedFieldCentric()).withName("Seed field centric"));

        primary.rightTrigger().and(primary.leftTrigger().negate())
                .whileTrue(commandFactory.cmdFireFuel(
                        ShooterVelocity.SHOOT,
                        HoodPosition.ALLIANCE_ZONE)
                        .withName("Shoot default"));

        primary.rightTrigger().and(primary.leftTrigger())
                .whileTrue(commandFactory.cmdFireFuel(
                        () -> getVelocityBasedOnTargetDistance(),
                        () -> getHoodPositionBasedOnZone().rotations)
                        .withName("Shoot by distance"));

        primary.rightTrigger().onFalse((commandFactory.cmdStopFireFuel()
                .withName("Shoot Stop")));

        primary.leftTrigger().whileTrue(
                swerve.applyRequest(
                        () -> driveWithAngle
                                .withVelocityX(yLimiter.calculate(-primary.getLeftY() * (MaxSpeed * 0.5)))
                                .withVelocityY(xLimiter.calculate(-primary.getLeftX() * (MaxSpeed * 0.5)))
                                .withHeadingPID(15, 0, 0)
                                .withTargetDirection(getRotationToTargetBasedOnZone()))
                        .withName("Field centric facing angle"));

        primary.leftTrigger().and(robotInRange)
                .onTrue(Commands.runOnce(() -> primary.setRumble(RumbleType.kBothRumble,
                        0.3)).withName("Rumble on"))
                .onFalse(Commands.runOnce(() -> primary.setRumble(RumbleType.kBothRumble,
                        0)).withName("Rubmle off"));

        primary.b().whileTrue(
                swerve.applyRequest(
                        () -> driveWithAngle
                                .withVelocityX(yLimiter.calculate(-primary.getLeftY() * (MaxSpeed * 0.33)))
                                .withVelocityY(xLimiter.calculate(-primary.getLeftX() * (MaxSpeed * 0.33)))
                                .withHeadingPID(15, 0, 0)
                                .withTargetDirection(swerve.getOperatorForwardDirection().plus(Rotation2d.k180deg)))
                        .withName("Snap backwards"));

        primary.a().whileTrue(
                swerve.applyRequest(
                        () -> driveWithAngle
                                .withVelocityX(yLimiter.calculate(-primary.getLeftY() * (MaxSpeed * 0.33)))
                                .withVelocityY(xLimiter.calculate(-primary.getLeftX() * (MaxSpeed * 0.33)))
                                .withHeadingPID(15, 0, 0)
                                .withTargetDirection(swerve.getOperatorForwardDirection()))
                        .withName("Snap forward"));

        primary.x().whileTrue(
                Commands.sequence(
                        Commands.either(
                                commandFactory.cmdPathFindToPose(ShootingLocation.LEFT.pose),
                                commandFactory.cmdPathFindToPose(ShootingLocation.RIGHT.pose),
                                () -> {
                                    var pose = swerve.getState().Pose;
                                    var leftDiff = ShootingLocation.LEFT.pose.getTranslation()
                                            .getDistance(pose.getTranslation());
                                    var rightDiff = ShootingLocation.RIGHT.pose.getTranslation()
                                            .getDistance(pose.getTranslation());
                                    // When PathPlanner flips the point, it does so by mirroring it over the Y axis.
                                    // So left becomes right and right becomes left on the red side.
                                    // Flipping the conditional for red allows for "left" to still be on the left
                                    // side of the field.
                                    // TODO: A map similar to what is used in the ShooterStrategyManager would work
                                    // better for this.

                                    if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red) {
                                        return leftDiff > rightDiff;
                                    } else {
                                        return leftDiff < rightDiff;
                                    }
                                }),
                        swerve.applyRequest(
                                () -> driveWithAngle
                                        .withVelocityX(0)
                                        .withVelocityY(0)
                                        .withHeadingPID(15, 0, 0)
                                        .withTargetDirection(getRotationToTargetBasedOnZone()))
                                .withTimeout(0.5)
                                .withName("Field centric facing angle")));
        primary.povDown().whileTrue(commandFactory.cmdOuttake()).onFalse(commandFactory.cmdHomeostasis());

        primary.rightBumper().onTrue(commandFactory.cmdStartCollectFuelPercentOut().withName("Collect fuel")
                .andThen(Commands.runOnce(() -> hopperExtended = true)));

        primary.leftBumper().onTrue(commandFactory.cmdStopCollectFuelPercentOut().withName("Stop collect fuel")
                .andThen(Commands.runOnce(() -> hopperExtended = false)));
    }

    private void addPathAuto(String name, String pathName) {
        try {
            autoChooser.addOption(name, new PathPlannerAuto(pathName));
        } catch (Exception e) {
            // Exceptions are now caught in the PathPlannerAuto constructor and this should
            // never run. Leaving it in place to catch any edge cases.
            DataLogManager.log(String.format("GatorBot: Not able to build auto routines! %s", e.getMessage()));
        }
    }

    private void configureAutoCommands() {
        /*
         * Do nothing as default is a human safety condition, this should always be the
         * default
         */
        autoChooser.setDefaultOption("Do nothing", new WaitCommand(15));
        addPathAuto("LeftTrenchSingleSweep", "LeftTrenchSingleSweep");
        addPathAuto("LeftTrenchSingleSweepAndDepot", "LeftTrenchSingleSweepAndDepot");
        addPathAuto("LeftTrenchDoubleSweep", "LeftTrenchDoubleSweep");
        addPathAuto("RightTrenchSingleSweep", "RightTrenchSingleSweep");
        addPathAuto("RightTrenchDoubleSweep", "RightTrenchDoubleSweep");
        addPathAuto("CenterDepotOutpost", "CenterDepotOutpost");
        addPathAuto("CenterBackupShoot", "CenterBackupShoot");

        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    private void configureNamedCommands() {
        NamedCommands.registerCommand("FireFuel",
                commandFactory.cmdFireFuel(
                        ShooterVelocity.SHOOT,
                        HoodPosition.ALLIANCE_ZONE).withTimeout(2.5)
                        .andThen(commandFactory.cmdStopFireFuel()));

        NamedCommands.registerCommand("FireFuelByDistance",
                commandFactory.cmdFireFuel(
                        () -> getVelocityBasedOnTargetDistance(),
                        () -> getHoodPositionBasedOnZone().rotations).withTimeout(4)
                        .andThen(commandFactory.cmdStopFireFuel()));

        NamedCommands.registerCommand("CollectFuel", commandFactory.cmdCollectFuel());

        NamedCommands.registerCommand("WarmShooter",
                shooter.cmdSetMotorVelocity(ShooterVelocity.SHOOT));
    }
}
