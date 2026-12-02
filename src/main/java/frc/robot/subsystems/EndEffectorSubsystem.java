package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class EndEffectorSubsystem extends SubsystemBase {

    private final TalonFX mEndEffector = new TalonFX(Constants.EndEffectorConstants.K_END_EFFECTOR);
    private final VelocityVoltage mVelocity = new VelocityVoltage(0).withSlot(0);

     public EndEffectorSubsystem() {
        /** configure motors*/
        TalonFXConfiguration configuration = new TalonFXConfiguration();
        
        configuration.Slot0.kS = Constants.EndEffectorConstants.KS;
        configuration.Slot0.kV = Constants.EndEffectorConstants.KV;
        configuration.Slot0.kP = Constants.EndEffectorConstants.KP;
        configuration.Slot0.kI = Constants.EndEffectorConstants.KI;
        configuration.Slot0.kD = Constants.EndEffectorConstants.KD;

        /** apply configuation, set the brake (EF stops) as neutral (0V behavior) */
        mEndEffector.setNeutralMode(NeutralModeValue.Brake);
        mEndEffector.getConfigurator().apply(configuration);

    }

    /** function for stopping the motor, if needed */
    public void stopEndEffector() {
        mEndEffector.stopMotor();}
 
    public double getEndEffectorSpeed() {
      return mEndEffector.getVelocity().getValueAsDouble();
    }

    public TalonFX returnEndEffector() {
      return mEndEffector;}

    public void setEndEffectorSpeed (double targetSpeed) {
      double targetVoltage = Math.max(Constants.EndEffectorConstants.MAX_RPS,
      Math.min(Constants.EndEffectorConstants.MAX_RPS, targetSpeed));
      mEndEffector.setControl(mVelocity.withVelocity(targetVoltage));}
  
    /** sets negative velocity for outtake, so that motor reverse direction and spins outwards */
    /** CHECK IF NEED TO SWITCH */

    public void setIntakeVelocity()
    {setEndEffectorSpeed(Math.abs(Constants.PresetConstants.END_EFFECTOR_INTAKE_SPEED));}

    public void setOuttakeVelocity()
    {setEndEffectorSpeed(-Math.abs(Constants.PresetConstants.END_EFFECTOR_INTAKE_SPEED));}

    /** all intake, outtake, and carry commands */
    public Command intakeBall() {
      return runEnd(this::setIntakeVelocity, this::stopEndEffector);
    }

    public Command outtakeBall() {
      return runEnd(this::setOuttakeVelocity, this::stopEndEffector);
    }
  
  }
    