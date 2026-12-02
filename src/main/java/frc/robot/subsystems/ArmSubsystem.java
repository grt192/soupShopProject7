package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/** OH MY DAYS DO NOT FORGET THAT EVERYTHING IS IN RADIANS!!
 * assume that 0 radians = horiztonal for encoder, but if shifted then need offset by pi/2 or something */

public class ArmSubsystem extends SubsystemBase{
    private final TalonFX mArmPivot = new TalonFX(Constants.ArmPivotConstants.K_ARM);
    
    private final TrapezoidProfile.Constraints mConstraints = new TrapezoidProfile.Constraints(Constants.ArmPivotConstants.MAX_VELOCITY, 
    Constants.ArmPivotConstants.MAX_ACCELERATION);
    private final ProfiledPIDController mPidController = new ProfiledPIDController(Constants.ArmPivotConstants.KP, 
    Constants.ArmPivotConstants.KI, Constants.ArmPivotConstants.KD, mConstraints);

    private final ArmFeedforward mArmFeedforward = new ArmFeedforward(Constants.ArmPivotConstants.KS, 
    Constants.ArmPivotConstants.KG, Constants.ArmPivotConstants.KV, Constants.ArmPivotConstants.KA);
    
    private double targetAngle = 0;

    public ArmSubsystem() {
        
        TalonFXConfiguration ArmConfiguration = new TalonFXConfiguration();
       
        /** the pivot needs brake -> when stopped, will stay in place rather than fall down */
        ArmConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        /** voltage limits idk */
    
        /** apply configuration settings */
        mArmPivot.getConfigurator().apply(ArmConfiguration);

        mPidController.setTolerance(Constants.ArmPivotConstants.ANGLE_TOLERANCE);
        mPidController.reset(returnArmAngle());}


 /** set the target angle, make sure its within limits so it's within bounds of max/min angle
  * if outside of bounds, it'll just set at max or min depending on how off target is*/

public void setArmTargetAngleRadians(double targetDegrees) {
    double targetRad = Math.toRadians(targetDegrees);
    this.targetAngle = Math.max(Constants.ArmPivotConstants.MIN_ANGLE_RADIANS,
    Math.min(Constants.ArmPivotConstants.MAX_ANGLE_RADIANS, targetRad));
  }

public double returnArmAngle() {
    /** get the current rotations, convert to angle, then convert to radians */
    double currentRotations = mArmPivot.getPosition().getValueAsDouble();
    double currentAngle =  currentRotations/Constants.ArmPivotConstants.ROTATION_PER_ANGLE;
    return Math.toRadians(currentAngle);}

public TalonFX returnArm()
    {return mArmPivot;}

public boolean atTargetAngle() {
    return mPidController.atGoal();}

private double clampVoltage (double volts, double maxVolts) {
    return Math.max(-maxVolts, Math.min(volts, maxVolts));
}

public Command setArmAngle(double targetDegrees) {
    return runOnce(()-> setArmTargetAngleRadians(targetDegrees));
}

/** all intake, outtake, and carry commands */
public Command intakeBall() {
    return setArmAngle(Constants.PresetConstants.ARM_INTAKE_ANGLE);
}

public Command outtakeHighShelf() {
    return setArmAngle(Constants.PresetConstants.ARM_HIGH_OUTTAKE_ANGLE);
}

public Command outtakeLowShelf() {
    return setArmAngle(Constants.PresetConstants.ARM_LOW_OUTTAKE_ANGLE);
}

public Command carryBall() {
    return setArmAngle(Constants.PresetConstants.ARM_CARRY_ANGLE);
}

@Override
public void periodic() {
    double currentAngle = returnArmAngle();

    /** calculating the gap between current and target using PID! */
    double PIDOutputVolts = mPidController.calculate(currentAngle, targetAngle);
    /** the current step of trapezoid tbh im graspin at straws here! */
    TrapezoidProfile.State state = mPidController.getSetpoint();
    /** calculates the feedforward velocity needed to bridge the gap given the gravity, etc.*/
    double outputVolts = mArmFeedforward.calculate(state.position, state.velocity);
    /** 
     * clamp to remain within bounds of 12.5? volts */
    double totalVolts = clampVoltage(outputVolts + PIDOutputVolts, Constants.ArmPivotConstants.NOMINAL_VOLTAGE);
    mArmPivot.setVoltage(totalVolts);
}
}
