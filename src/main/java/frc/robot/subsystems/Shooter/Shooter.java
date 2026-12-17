package frc.robot.subsystems.Shooter;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.SignalLogger;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Seconds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.Shooter.ShooterIO.ShooterIOInputs;

public class Shooter extends SubsystemBase {
    private final SysIdRoutine shooterSysIdRoutine;
    private final ShooterIOInputs inputs;
    private final ShooterIO io;

    public Shooter(ShooterIO io){
        this.io = io;
        this.shooterSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Seconds.getBaseUnit()).of(ShooterConstants.SYSID_RAMP_RATE_V_PER_SEC),
                Volts.of(ShooterConstants.SYSID_MAX_VOLTAGE),
                null,
                (State) -> SignalLogger.writeString("SysIdShooter_State", State.toString())
            ),
            new SysIdRoutine.Mechanism(
                (volts) -> io.runRightShootVolts(volts.in(Volts)),
                null,
                this
            )
        );
        inputs = new ShooterIOInputs();
    }

    public boolean isAtSetPoint(){
        return io.isLeftShootAtSetPoint() && io.isRightShootAtSetPoint();

    }

    public Command setRightVelocity(double velocityRPS) {
        return this.run(() -> io.setRightShootVelocity(velocityRPS));

    }

        public Command setRightVelocity(DoubleSupplier velocityRPS) {
        return this.run(() -> io.setRightShootVelocity(velocityRPS.getAsDouble()));

    }

    public Command setLeftVelocity(double velocityRPS) {
        return this.run(() -> io.setLeftShootVelocity(velocityRPS));

    }

    public Command setLeftVelocity(DoubleSupplier velocityRPS) {
        return this.run(() -> io.setLeftShootVelocity(velocityRPS.getAsDouble()));
    }

    public Command setBothVelocity(double velocityRPS) {
        return this.run(() -> {
            io.setLeftShootVelocity(velocityRPS);
            io.setRightShootVelocity(velocityRPS);
        });

    }

    public Command setBothVelocity(DoubleSupplier velocityRPS) {
        return this.run(() -> {
            double vel = velocityRPS.getAsDouble();
            io.setLeftShootVelocity(vel);
            io.setRightShootVelocity(vel);
        });

    }
    

    public Command setBothPercentageOutput(double power) {
        return this.run(() -> {
            io.setLeftShootPower(power);
            io.setRightShootPower(power);
        });
    }
    
    public Command setRightPercentage(double power) {
        return this.run(() -> io.setRightShootPower(power));

    }

    public Command setLeftPercentage(double power) {
        return this.run(() -> io.setLeftShootPower(power));

    }

    public Command runVolts(double voltage){
        return this.run(()-> io.runRightShootVolts(voltage));

    }

    public Command setVelocity(DoubleSupplier velocityRPS) {
        return this.run(() -> io.setRightShootVelocity(velocityRPS.getAsDouble()));

    }

    public Command keepCurrentVelocity() {
        return setVelocity(() -> inputs.rightVelocityRPS);

    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return shooterSysIdRoutine.quasistatic(direction);

    }
     
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return shooterSysIdRoutine.dynamic(direction);

    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);

        Logger.recordOutput("Shooter/Right/Master/Is At Setpoint", io.isRightShootAtSetPoint());
        Logger.recordOutput("Shooter/Right/Master/Setpoint RPS", inputs.rightSetpointVelocity);
        Logger.recordOutput("Shooter/Right/Master/Current AMPs", inputs.rightCurrentAmps);
        Logger.recordOutput("Shooter/Right/Master/Velocity RPS", inputs.rightVelocityRPS);
        Logger.recordOutput("Shooter/Right/Master/Voltage", inputs.rightVoltage);
        Logger.recordOutput("Shooter/Right/Master/Power", inputs.rightPower);
        Logger.recordOutput("Shooter/Right/Master/Motor Connected", inputs.isRightShooterMotorConnected);

        Logger.recordOutput("Shooter/Right/Slave/Current AMPs", inputs.rightSlaveCurrentAmps);
        Logger.recordOutput("Shooter/Right/Slave/Velocity RPS", inputs.rightSlaveVelocityRPS);
        Logger.recordOutput("Shooter/Right/Slave/Voltage", inputs.rightSlaveVoltage);
        Logger.recordOutput("Shooter/Right/Slave/Power", inputs.rightSlavePower);
        Logger.recordOutput("Shooter/Right/Slave/Motor Connected", inputs.isRightSlaveMotorConnected);

        Logger.recordOutput("Shooter/Left/Master/Is At Setpoint", io.isLeftShootAtSetPoint());
        Logger.recordOutput("Shooter/Left/Master/Setpoint RPS", inputs.leftSetpointVelocity);
        Logger.recordOutput("Shooter/Left/Master/Current AMPs", inputs.leftCurrentAmps);
        Logger.recordOutput("Shooter/Left/Master/Velocity RPS", inputs.leftVelocityRPS);
        Logger.recordOutput("Shooter/Left/Master/Voltage", inputs.leftVoltage);
        Logger.recordOutput("Shooter/Left/Master/Power", inputs.leftPower);
        Logger.recordOutput("Shooter/Left/Master/Motor Connected", inputs.isLeftShooterMotorConnected);

        Logger.recordOutput("Shooter/Left/Slave/Current AMPs", inputs.leftSlaveCurrentAmps);
        Logger.recordOutput("Shooter/Left/Slave/Velocity RPS", inputs.leftSlaveVelocityRPS);
        Logger.recordOutput("Shooter/Left/Slave/Voltage", inputs.leftSlaveVoltage);
        Logger.recordOutput("Shooter/Left/Slave/Power", inputs.leftSlavePower);
        Logger.recordOutput("Shooter/Left/Slave/Motor Connected", inputs.isLeftSlaveMotorConnected);
    }

}