package frc.robot.subsystems.arm; //N/A

import static edu.wpi.first.units.Units.Amps; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Amps
import static edu.wpi.first.units.Units.Degrees; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Degrees
import static edu.wpi.first.units.Units.DegreesPerSecond; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#DegreesPerSecond
import static edu.wpi.first.units.Units.Volts; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Volts

import com.ctre.phoenix6.BaseStatusSignal; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/BaseStatusSignal.html
import com.ctre.phoenix6.StatusSignal; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/StatusSignal.html
import com.ctre.phoenix6.controls.MotionMagicVoltage; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/controls/MotionMagicVoltage.html
import com.ctre.phoenix6.controls.VoltageOut; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/controls/VoltageOut.html
import com.ctre.phoenix6.hardware.ParentDevice; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/hardware/ParentDevice.html
import com.ctre.phoenix6.hardware.Pigeon2; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/hardware/Pigeon2.html
import com.ctre.phoenix6.hardware.TalonFX; //https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/hardware/TalonFX.html

import au.grapplerobotics.LaserCan; //N/A
import edu.wpi.first.math.filter.Debouncer; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/filter/Debouncer.html
import edu.wpi.first.units.measure.Angle; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/measure/Angle.html
import edu.wpi.first.units.measure.AngularVelocity; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/measure/AngularVelocity.html
import edu.wpi.first.units.measure.Current; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/measure/Current.html
import edu.wpi.first.units.measure.Voltage; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/measure/Voltage.html
import frc.robot.Constants.Ports; //N/A

public class ArmIOReal implements ArmIO {
    private final TalonFX pivotMotor, algaeMotor, coralMotor; //Declaring our TalonFX motors
    private final Pigeon2 pigeon; //Declaring our Pigeon2 encoder
    /* An encoder is a electronic device which measures rotational motion and converts it to digital signals
    */
    private final LaserCan lasercan; //Declaring our LaserCan
//Signals are real-time data. Below are all the signals that will be used.
    private final StatusSignal<Angle> pivotPos, pigeonRoll;
    private final StatusSignal<AngularVelocity> pivotVel, algaeVel, coralVel, pigeonRollVel;
    private final StatusSignal<Voltage> pivotVol, algaeVol, coralVol;
    private final StatusSignal<Current> pivotCur, algaeCur, coralCur;
 
 /*Debouncers are filters which basically tracks how much time a value changes and determines if it is considered changed or not.
    Examples: The arm is in a downward position (Value: 0)...
        Ex. Changed Confirm
            Roman pushes the button to lift it to an upward position (Value: 1). The arm stays in this position for more than x seconds -> deemed stable so change 0 to 1
        Ex. Not Changed Confirm
            Another teams bot suddenly HITS the arm. It goes flying into an upward position (Value: 1), but due to gravity it comes back down less than x seconds later. It wouldn't be logical to change the value in this case.

    */
    private final Debouncer pivotConnectedDebouncer = new Debouncer(0.5);//How long does the connection have to stay or break until we consider it to be changed? 0.5 seconds
    private final Debouncer algaeConnectedDebouncer = new Debouncer(0.5);//How long does the connection have to stay or break until we consider it to be changed? 0.5 seconds
    private final Debouncer coralConnectedDebouncer = new Debouncer(0.5);//How long does the connection have to stay or break until we consider it to be changed? 0.5 seconds
/*
Motion Magic Voltage adjusts the voltage automatically in order to optimally reach the target position.
*/
    private final MotionMagicVoltage pivotOut = new MotionMagicVoltage(0);
/*
The VoltageOut sends a request to the Motor Controller to output a certain Voltage.
If the supply of voltage, how much we have, is less than the requested voltage, then the supply of voltage will out.
*/
    private final VoltageOut algaeOut = new VoltageOut(0); //A variable representing the amount of voltage to the algae wheels we want to output
    private final VoltageOut coralOut = new VoltageOut(0); //A variable representing the amount of voltage to the coral wheels we want to output
//**************************CONSTRUCTOR**************************//
    public ArmIOReal() {
        pivotMotor = new TalonFX(Ports.ARM_PIVOT); //Instantiazation of our pivot motor
        algaeMotor = new TalonFX(Ports.ARM_ALGAE);//Instantiazation of our algae motor which controls the algae wheels
        coralMotor = new TalonFX(Ports.ARM_CORAL);//Instantiazation of our coral motor which controls the coral wheels
        pigeon = new Pigeon2(Ports.ARM_ENCODER);//Instantiazation of our Pigeon2 encoder
        lasercan = new LaserCan(Ports.ARM_SENSOR);//Instantiazation of our LaserCan sensor

        //get the Configurator (returns a Configurator object, so that we can retrieve, apply, or reset values)
        //Apply (modify certain values through the configurator) the config from ArmConstants
        pivotMotor.getConfigurator().apply(ArmConstants.pivotConfig); 
        algaeMotor.getConfigurator().apply(ArmConstants.algaeConfig);
        coralMotor.getConfigurator().apply(ArmConstants.coralConfig);
        pigeon.getConfigurator().apply(ArmConstants.pigeonConfig);
//The initial values of all our signals.
        pivotPos = pivotMotor.getPosition(); //The position of the pivot motor
        pivotVel = pivotMotor.getVelocity();//The velocity of the pivot motor
        pivotVol = pivotMotor.getMotorVoltage();//The voltage of the pivot motor
        pivotCur = pivotMotor.getStatorCurrent();

        algaeVel = algaeMotor.getVelocity();//The velocity of the algae motor
        algaeVol = algaeMotor.getMotorVoltage();//The voltage of the algae motor
        algaeCur = algaeMotor.getStatorCurrent();

        coralVel = coralMotor.getVelocity();//The velocity of the coral motor
        coralVol = coralMotor.getMotorVoltage();//The voltage of the coral motor
        coralCur = coralMotor.getStatorCurrent();

        pigeonRoll = pigeon.getRoll();
        pigeonRollVel = pigeon.getAngularVelocityXWorld();
/*
setUpdateFrequencyForAll(double x, BaseStatusSignal signals)
x is the rate to publish the signal in Hz -> the unit of measurement for frequency, 1 cycle per second. (x > 4 (0 is none); x < 1000) 
               - In this case its 50 cycles per second
We will set a uniform frequency, how often the signals will update, to all of the provided signal parameters.
It returns either a StatusCode (which will point out what is stopping it from running through) or OK (1.1)

*/
        BaseStatusSignal.setUpdateFrequencyForAll(50,
                pivotPos, pivotVol, pivotCur, pigeonRoll, pigeonRollVel,
                algaeVel, algaeVol, algaeCur, coralVel, coralVol, coralCur);
/*
Similar to setUpdateFrquencyForAll...optimizeBusUtilizationForAll(double x, ) messes with frequency. Its purpose is to lower to frequency hence reducing CanBUS traffic.
But unlike it, it does this for the entire device and not merely just individual signals. 
What's the connection between signals and devices? Signals are data from devices.

It returns either a StatusCode (which will point out what is stopping it from running through) or OK (1.1)
*/
        ParentDevice.optimizeBusUtilizationForAll(pivotMotor, algaeMotor, coralMotor, pigeon);
    }

    @Override
    public void updateInputs(ArmIOInputs io) {
        /*The refreshAll method refreshes the provided signals aka parameters. Meaning it updates them with new real time data.
        The method will return a OK StatusCode if the refresh was successful or it will return another StatusCode indicating the first signal that encountered a problem.
        We can call .getStatus on each of our parameters to find which one failed.
            - This method runs parallel wise, meaning as it can run simultaneously with other lines
        */
        var pivotStatus = BaseStatusSignal.refreshAll(pivotPos, pivotVel, pivotVol, pivotCur); //The variable pivotStatus is answering the question. Can our signals or data associated with pivot be refreshed (with no error)?
        var algaeStatus = BaseStatusSignal.refreshAll(algaeVel, algaeVol, algaeCur);//The algae pivotStatus is answering the question. Can our signals or data associated with algae be refreshed (with no error)?
        var coralStatus = BaseStatusSignal.refreshAll(coralVel, coralVol, coralCur);//The variable coralStatus is answering the question. Can our signals or data associated with coral be refreshed (with no error)?
        var pigeonStatus = BaseStatusSignal.refreshAll(pigeonRoll, pigeonRollVel);//The variable pigeonStatus is answering the question. Can our signals or data associated with pigeon be refreshed (with no error)?
        /*Gets the cached value from the status signal. 
        Caching is when we store values in a temporary storage to allow for faster and more effiecient access.
        Rather than having to grab it from a slower storage. 
        Think of it as when you store your pencil...
                you probably use your pencil more often than a ruler, so its probably in your pencil case
                but your ruler is probably in your backpack for more occasional uses.
        */
        io.pivotPositionDeg = pivotPos.getValue().in(Degrees);
        io.pivotVelocityDegPerSec = pivotVel.getValue().in(DegreesPerSecond);
        io.pivotVoltage = pivotVol.getValue().in(Volts);
        io.pivotCurrent = pivotCur.getValue().in(Amps);

        io.algaeVelocityDegPerSec = algaeVel.getValue().in(DegreesPerSecond);
        io.algaeVoltage = algaeVol.getValue().in(Volts);
        io.algaeCurrent = algaeCur.getValue().in(Amps);
        
        io.coralVelocityDegPerSec = coralVel.getValue().in(DegreesPerSecond);
        io.coralVoltage = coralVol.getValue().in(Volts);
        io.coralCurrent = coralCur.getValue().in(Amps);

        io.pivotEncoderPositionDeg = pigeonRoll.getValueAsDouble();
        io.pivotEncoderVelocityDegPerSec = pigeonRollVel.getValueAsDouble();
    /*If we could successfully refresh / update the signal status' for the various mechanisms, meaning the status is OK then the mechanism should be connected.
    */
        io.pivotConnected = pivotConnectedDebouncer.calculate(pivotStatus.isOK());
        io.algaeConnected = algaeConnectedDebouncer.calculate(algaeStatus.isOK());
        io.coralConnected = coralConnectedDebouncer.calculate(coralStatus.isOK());
        io.pivotEncoderConnected = pivotConnectedDebouncer.calculate(pigeonStatus.isOK());

        var mes = lasercan.getMeasurement(); //How far or close is the object we are measuring? 
        io.sensorDistanceMillimeters = mes == null || mes.status != LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT ? 1000 : mes.distance_mm; //If we don't have a measurement, either because its out of range or its not working, then set our distance to 1000mm. Otherwise get the actual measurement.
        io.laserCANConnected = mes!=null; //Are we getting measurments? If we're getting nothing (null) then its Connected, true. Else its not connected and false.
        io.laserCANStatus = mes == null ? -1 : mes.status; //If the measurement we're getting is nothing (null) then set the status to -1, else get the status.
    }

    /* withPosition(double newPosition) Takes in a target/requested position that we set.
    The MotionMagicVoltage, pivotOut, will adjust the voltage automatically in order to optimally reach the target position
    Then after its been "cleaned" up we can finalize the request and send it to the motor. 
    */
   /*
   */
    @Override
    public void setPivotClosedLoop(double value) {
        pivotMotor.setControl(pivotOut.withPosition(value));
    }
    //Simpler way of doing the above, but there is no cleaning/adjusting done.
    @Override
    public void setPivotOpenLoop(double value) {
        pivotMotor.setVoltage(value);
    }

    @Override
    public void setAlgaeVoltage(double value) {
        algaeMotor.setControl(algaeOut.withOutput(value));
    }

    @Override
    public void setCoralVoltage(double value) {
        coralMotor.setControl(coralOut.withOutput(value));
    }

    @Override
    public void resetState() {
        pivotMotor.setPosition(pigeonRoll.refresh().getValue()); //Update the pigeonRoll signal value and then get it.
    }

    @Override
    public void syncPigeon() {
        pivotMotor.setPosition(pigeonRoll.refresh().getValue()); //Update the pigeonRoll signal value and then get it.
    }
}
