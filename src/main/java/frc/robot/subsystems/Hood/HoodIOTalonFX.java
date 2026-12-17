package frc.robot.subsystems.Hood;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.HoodConstants;

public class HoodIOTalonFX implements HoodIO {
    private final TalonFXConfiguration leftConfig;
    private final TalonFXConfiguration rightConfig;
    private final TalonFX rightHood;
    private final TalonFX leftHood;

    private final Slot0Configs motorConfig;

    private final PositionDutyCycle rightPositionRequest = new PositionDutyCycle(0);
    private final PositionDutyCycle leftPositionRequest = new PositionDutyCycle(0);
    private final VoltageOut rightVoltageRequest = new VoltageOut(0);
    private final VoltageOut leftVoltageRequest = new VoltageOut(0);

    private double rightSetPointRotations = 0;
    private double leftSetPointRotations = 0;

    private double minAngle;
    private double maxAngle;

    public HoodIOTalonFX(){
        rightHood = new TalonFX(HoodConstants.RIGHT_ID);
        leftHood = new TalonFX(HoodConstants.LEFT_ID);

        rightHood.setNeutralMode(NeutralModeValue.Brake);
        leftHood.setNeutralMode(NeutralModeValue.Brake);

        motorConfig = new Slot0Configs()
            .withKP(HoodConstants.KP)
            .withKI(HoodConstants.KI)
            .withKD(HoodConstants.KD);
        
        minAngle = HoodConstants.MIN_ANGLE;
        maxAngle = HoodConstants.MAX_ANGLE;

        MotorOutputConfigs rightMotorOutputConfigs = new MotorOutputConfigs();
        rightMotorOutputConfigs.PeakForwardDutyCycle = HoodConstants.MAX_POWER;
        rightMotorOutputConfigs.PeakReverseDutyCycle = HoodConstants.MIN_POWER;
        rightMotorOutputConfigs.NeutralMode = NeutralModeValue.Brake;
        
        MotorOutputConfigs leftMotorOutputConfigs = new MotorOutputConfigs();
        leftMotorOutputConfigs.PeakForwardDutyCycle = HoodConstants.MAX_POWER;
        leftMotorOutputConfigs.PeakReverseDutyCycle = HoodConstants.MIN_POWER;
        leftMotorOutputConfigs.Inverted = InvertedValue.Clockwise_Positive;
        leftMotorOutputConfigs.NeutralMode = NeutralModeValue.Brake;

        SoftwareLimitSwitchConfigs limitSwitchConfigs = new SoftwareLimitSwitchConfigs();
        limitSwitchConfigs.ForwardSoftLimitThreshold = HoodConstants.MAX_POSITION;
        limitSwitchConfigs.ReverseSoftLimitThreshold = HoodConstants.MIN_POSITION;
        limitSwitchConfigs.ForwardSoftLimitEnable = true;
        limitSwitchConfigs.ReverseSoftLimitEnable = true;

        CurrentLimitsConfigs currentLimitsConfig = new CurrentLimitsConfigs();
        currentLimitsConfig.StatorCurrentLimit = HoodConstants.STATOR_CURRENT_LIMIT;
        currentLimitsConfig.SupplyCurrentLimit = HoodConstants.SUPPLY_CURRENT_LIMIT;
        currentLimitsConfig.SupplyCurrentLowerLimit = HoodConstants.SUPPLY_CURRENT_LOWER_LIMIT; 

        leftConfig = new TalonFXConfiguration()
            .withSlot0(motorConfig)
            .withMotorOutput(leftMotorOutputConfigs)
            .withSoftwareLimitSwitch(limitSwitchConfigs)
            .withCurrentLimits(currentLimitsConfig);
            
        rightConfig = new TalonFXConfiguration()
            .withSlot0(motorConfig)
            .withMotorOutput(rightMotorOutputConfigs)
            .withSoftwareLimitSwitch(limitSwitchConfigs)
            .withCurrentLimits(currentLimitsConfig);

        rightHood.getConfigurator().apply(rightConfig);
        leftHood.getConfigurator().apply(leftConfig);

        rightHood.setPosition(0);
        leftHood.setPosition(0);

    }

    @Override
    public void runRightHoodVolts(double volts) {
        rightHood.setControl(rightVoltageRequest.withOutput(volts));

    }

    @Override
    public void runLeftHoodVolts(double volts) {
        leftHood.setControl(leftVoltageRequest.withOutput(volts));

    }

    @Override
    public void setRightHoodPosition(double position) {
        rightSetPointRotations = position;
        rightHood.setControl(rightPositionRequest.withPosition(position));

    }
    
    @Override
    public void setLeftHoodPosition(double position) {
        leftSetPointRotations = position;
        leftHood.setControl(leftPositionRequest.withPosition(position));

    }

    @Override
    public boolean isRightHoodAtSetPoint() {
        return Math.abs(rightSetPointRotations - rightHood.getPosition().getValueAsDouble()) < HoodConstants.TOLERANCE;

    }

     @Override
    public boolean isLeftHoodAtSetPoint() {
        return Math.abs(leftSetPointRotations - leftHood.getPosition().getValueAsDouble()) < HoodConstants.TOLERANCE;

    }

    @Override
    public void setRightHoodAngle(double angle) {
        rightSetPointRotations = angleToPosition(angle);
        rightHood.setControl(rightPositionRequest.withPosition(rightSetPointRotations));

    }

    @Override
    public void setLeftHoodAngle(double angle) {
        leftSetPointRotations = angleToPosition(angle);
        leftHood.setControl(leftPositionRequest.withPosition(leftSetPointRotations));

    }
    

    public double angleToPosition(double angle) {
        return HoodConstants.MIN_POSITION + (angle - minAngle) * (HoodConstants.MAX_POSITION - HoodConstants.MIN_POSITION) / (maxAngle - minAngle);
        
    }

    public double positionToAngle(double position) {
        return minAngle + (position - HoodConstants.MIN_POSITION) * (maxAngle - minAngle) / (HoodConstants.MAX_POSITION - HoodConstants.MIN_POSITION);

    }  
    
    @Override
    public void updateInputs(HoodIOInputs inputs) {
        inputs.rightHoodMotorConnected = 
        BaseStatusSignal.refreshAll(
            rightHood.getSupplyCurrent(),
            rightHood.getMotorVoltage(), 
            rightHood.getPosition(), 
            rightHood.getVelocity()
        ).isOK();

        inputs.rightSupplyCurrentAmps = rightHood.getSupplyCurrent().getValueAsDouble();
        inputs.rightPositionRotations = rightHood.getPosition().getValueAsDouble();
        inputs.rightVelocityRpm = rightHood.getVelocity().getValueAsDouble() * 60;
        inputs.rightAppliedVolts = rightHood.getMotorVoltage().getValueAsDouble();
        inputs.rightAngle = positionToAngle(inputs.rightPositionRotations);
        inputs.rightSetpointAngle = positionToAngle(rightSetPointRotations);
        inputs.rightSetpointRotations = rightSetPointRotations; 
        inputs.rightIsAtSetPoint = isRightHoodAtSetPoint(); 
        
        inputs.leftHoodMotorConnected = 
        BaseStatusSignal.refreshAll(
            leftHood.getSupplyCurrent(),
            leftHood.getMotorVoltage(), 
            leftHood.getPosition(), 
            leftHood.getVelocity()
        ).isOK();

        inputs.leftSupplyCurrentAmps = leftHood.getSupplyCurrent().getValueAsDouble();
        inputs.leftPositionRotations = leftHood.getPosition().getValueAsDouble();
        inputs.leftVelocityRpm = leftHood.getVelocity().getValueAsDouble() * 60;
        inputs.leftAppliedVolts = leftHood.getMotorVoltage().getValueAsDouble();
        inputs.leftAngle = positionToAngle(inputs.leftPositionRotations);
        inputs.leftSetpointAngle = positionToAngle(leftSetPointRotations);
        inputs.leftSetpointRotations = leftSetPointRotations;
        inputs.leftIsAtSetPoint = isLeftHoodAtSetPoint();  
    }

}