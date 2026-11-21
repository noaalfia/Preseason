package frc.robot.subsystems.Hood;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.AimAtPose;
import frc.robot.Constants.HoodConstants;
import frc.robot.subsystems.Hood.HoodIO.HoodIOInputs;

import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.SignalLogger;

public class Hood extends SubsystemBase {
    private final SysIdRoutine hoodSysIdRoutine;
    private final HoodIOInputs inputs;
    private final HoodIO io;

    public Hood(HoodIO io) {
        this.io = io;
        inputs = new HoodIOInputs();
        this.hoodSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Seconds.getBaseUnit()).of(HoodConstants.SYSID_RAMP_RATE_V_PER_SEC),
                Volts.of(HoodConstants.SYSID_MAX_VOLTAGE),
                Seconds.of(HoodConstants.SYSID_TIMEOUT_SEC),
                (State) -> SignalLogger.writeString("SysIdHood_State", State.toString())
            ),
            new SysIdRoutine.Mechanism(
                (volts) -> io.runRightHoodVolts(volts.in(Volts)),
                null,
                this
            )

        );

    }

    public Command setTargetAngle(double angleDegrees) {
        return new RunCommand(() -> {
            io.setRightHoodAngle(angleDegrees);
        }, this);     

    }

    public Command setRightHoodPosition(double position) {
        return this.run(() -> io.setRightHoodPosition(position));

    }

    public Command setLeftHoodPosition(double position) {
        return this.run(() -> io.setLeftHoodPosition(position));

    }

    public Command setBothPosition(double position) {
        return this.run(() -> {
            io.setLeftHoodPosition(position);
            io.setRightHoodPosition(position);
        });

    }

        public Command setBothPosition(DoubleSupplier position) {
        return this.run(() -> {
            double pos = position.getAsDouble();
            io.setLeftHoodPosition(pos);
            io.setRightHoodPosition(pos);
        });

    }

    public Command keepCurrentAngle() {
        return setBothPosition(()-> inputs.leftPositionRotations);

    }

    public Command setPosition(DoubleSupplier position) {
        return this.run(() -> io.setRightHoodPosition(position.getAsDouble()));

    }

    public Command runVolts(double volts) {
        return this.run(() -> io.runRightHoodVolts(volts));

    }
     
    public Command setRightAngle(double angle) {
        return this.run(()-> io.setRightHoodAngle(angle));

    }

    public Command setRightAngle(DoubleSupplier angle) {
        return this.run(() -> io.setRightHoodAngle(angle.getAsDouble()));
    }

    public Command setLeftAngle(double angle) {
        return this.run(()-> io.setLeftHoodAngle(angle));

    }

    public Command setBothAngle(double angle) {
        return this.run(() -> {
            io.setLeftHoodAngle(angle);
            io.setRightHoodAngle(angle);
        });
    }

    public Command setBothAngle(DoubleSupplier angle) {
        return this.run(() -> {
            double ang = angle.getAsDouble();
            io.setLeftHoodAngle(ang);
            io.setRightHoodAngle(ang);
        });
    }
    
    public boolean isAtSetPoint() {
        return io.isRightHoodAtSetPoint() && io.isLeftHoodAtSetPoint();

    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return hoodSysIdRoutine.quasistatic(direction);

    }
     
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return hoodSysIdRoutine.dynamic(direction);

    }

    public Command autoAimCommand(Supplier<Pose2d> poseSupplier) {
        return Commands.run(() -> { 
            double targetAngleDegrees = AimAtPose.getPositionShoulderToTarget(poseSupplier.get());  
            
            Logger.recordOutput("Hood/Auto Aim Command/Target Angle", targetAngleDegrees);

            io.setLeftHoodAngle(targetAngleDegrees);
            io.setRightHoodAngle(targetAngleDegrees); 
        }, this);

    }

    @Override
    public void periodic(){
        io.updateInputs(inputs);
        Logger.recordOutput("Hood/Right/Position Rotations", inputs.rightPositionRotations); 
        Logger.recordOutput("Hood/Right/Setpoint Rotations", inputs.rightSetpointRotations);
        Logger.recordOutput("Hood/Right/Setpoint Angle", inputs.rightSetpointAngle);
        Logger.recordOutput("Hood/Right/Voltage", inputs.rightAppliedVolts);          
        Logger.recordOutput("Hood/Right/Is At SetPoint", isAtSetPoint());
        Logger.recordOutput("Hood/Right/Angle", inputs.rightAngle);

        Logger.recordOutput("Hood/Left/Position Rotations", inputs.leftPositionRotations); 
        Logger.recordOutput("Hood/Left/Setpoint Rotations", inputs.leftSetpointRotations);
        Logger.recordOutput("Hood/Left/Setpoint Angle", inputs.leftSetpointAngle);
        Logger.recordOutput("Hood/Left/Voltage", inputs.leftAppliedVolts);          
        Logger.recordOutput("Hood/Left/Is At SetPoint", isAtSetPoint());
        Logger.recordOutput("Hood/Left/Angle", inputs.leftAngle);
    }

}
