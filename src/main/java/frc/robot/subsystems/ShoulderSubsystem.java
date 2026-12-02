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

/** OH MY DAYS DO NOT FORGET THAT EVERYTHING IS IN RADIANS!! */

public class ShoulderSubsystem extends SubsystemBase{
    private final TalonFX mShoulderPivot = new TalonFX(Constants.ShoulderPivotConstants.K_SHOULDER);
    
    private final TrapezoidProfile.Constraints mConstraints = new TrapezoidProfile.Constraints(Constants.ShoulderPivotConstants.MAX_VELOCITY, 
    Constants.ShoulderPivotConstants.MAX_ACCELERATION);
    private final ProfiledPIDController mPidController = new ProfiledPIDController(Constants.ShoulderPivotConstants.KP, 
    Constants.ShoulderPivotConstants.KI, Constants.ShoulderPivotConstants.KD, mConstraints);

    private final ArmFeedforward mShoulderFeedforward = new ArmFeedforward(Constants.ShoulderPivotConstants.KS, 
    Constants.ShoulderPivotConstants.KG, Constants.ShoulderPivotConstants.KV, Constants.ShoulderPivotConstants.KA);
    
    private double targetAngle = 0;

    public ShoulderSubsystem() {
        
        TalonFXConfiguration ShoulderConfiguration = new TalonFXConfiguration();
       
        /** the pivot needs brake -> when stopped, will stay in place rather than fall down */
        ShoulderConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        /** voltage limits idk */
    
        /** apply configuration settings */
        mShoulderPivot.getConfigurator().apply(ShoulderConfiguration);

        mPidController.setTolerance(Constants.ShoulderPivotConstants.ANGLE_TOLERANCE);
        mPidController.reset(returnShoulderAngle());}


 /** set the target angle, make sure its within limits so it's within bounds of max/min angle
  * if outside of bounds, it'll just set at max or min depending on how off target is*/

public void setShoulderTargetAngleDegrees(double targetDegrees) {
    double targetRad = Math.toRadians(targetDegrees);
    this.targetAngle = Math.max(Constants.ShoulderPivotConstants.MIN_ANGLE,
    Math.min(Constants.ShoulderPivotConstants.MAX_ANGLE, targetRad));
  }

public double returnShoulderAngle() {
    /** get the current rotations, convert to angle, then convert to radians */
    double currentrotations = mShoulderPivot.getPosition().getValueAsDouble();
    double currentangle =  currentrotations/Constants.ShoulderPivotConstants.ROTATION_PER_ANGLE;
    return Math.toRadians(currentangle);}

public TalonFX returnShoulder()
    {return mShoulderPivot;}

public boolean atTargetAngle() {
    return mPidController.atGoal();}

private double clampVoltage (double volts, double maxVolts) {
    return Math.max(-maxVolts, Math.min(volts, maxVolts));
}

public Command setShoulderAngle(double targetDegrees) {
    return runOnce(()-> setShoulderTargetAngleDegrees(targetDegrees));
}

/** all intake, outtake, and carry commands */
public Command intakeBall() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_INTAKE_ANGLE);
}

public Command outtakeHighShelf() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_HIGH_OUTTAKE_ANGLE);
}

public Command outtakeLowShelf() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_LOW_OUTTAKE_ANGLE);
}

public Command carryBall() {
    return setShoulderAngle(Constants.PresetConstants.SHOULDER_CARRY_ANGLE);
}

@Override
public void periodic() {
    double currentAngle = returnShoulderAngle();

    /** calculating the gap between current and target using PID! */
    double PIDOutputVolts = mPidController.calculate(currentAngle, targetAngle);
    /** the current step of trapezoid tbh im graspin at straws here! */
    TrapezoidProfile.State state = mPidController.getSetpoint();
    /** calculates the feedforward velocity needed to bridge the gap given the gravity, etc.*/
    double outputVolts = mShoulderFeedforward.calculate(state.position, state.velocity);
    /** 
     * clamp to remain within bounds of 12.5? volts */
    double totalVolts = clampVoltage(outputVolts + PIDOutputVolts, Constants.ShoulderPivotConstants.NOMINAL_VOLTAGE);
    mShoulderPivot.setVoltage(totalVolts);
}
}
