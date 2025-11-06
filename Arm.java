package frc.robot.subsystems.arm; //N/A

import static edu.wpi.first.units.Units.Degrees; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Degrees
import static edu.wpi.first.units.Units.Rotations; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Rotations
import static edu.wpi.first.units.Units.Second; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Second
import static edu.wpi.first.units.Units.Seconds; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Seconds
import static edu.wpi.first.units.Units.Volts; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/units/Units.html#Volts
import org.littletonrobotics.junction.AutoLogOutput;  //N/A
import org.littletonrobotics.junction.Logger; //N/A

import edu.wpi.first.math.filter.Debouncer; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/filter/Debouncer.html
import edu.wpi.first.math.filter.Debouncer.DebounceType; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/filter/Debouncer.DebounceType.html
import edu.wpi.first.wpilibj.Alert; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/Alert.html
import edu.wpi.first.wpilibj.Alert.AlertType; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/Alert.AlertType.html
import edu.wpi.first.wpilibj2.command.Command; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj2/command/Command.html
import edu.wpi.first.wpilibj2.command.SubsystemBase; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj2/command/SubsystemBase.html
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine; //https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj2/command/sysid/SysIdRoutine.html
import frc.robot.subsystems.arm.ArmConstants.ArmPosition; //N/A

/**
 * The Arm Subsystem to score game pieces
 * Contains the Arm Pivot, Coral Scorer, and Algae Scorer mechanisms
 */
public class Arm extends SubsystemBase {
    private final ArmIO io; //------------------------------------------------------------------------------------------------------------------------ 
    private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged(); //----------------------------------------------------------------------
    private final Alert pivotDisconnectedAlert, algaeDisconnectedAlert, coralDisconnectedAlert, 
            pivotEncoderDisconnectedAlert, pivotSkippingAlert;  //Alerts that are sent to the driverstation and logs to alert us when the robot is in a certain condition
    private final Debouncer coralDebouncer, algaeCurrentDebouncer; 
    /*Debouncers are filters which basically tracks how much time a value changes and determines if it is considered changed or not.
    Examples: The arm is in a downward position (Value: 0)...
        Ex. Changed Confirm
            Roman pushes the button to lift it to an upward position (Value: 1). The arm stays in this position for more than x seconds -> deemed stable so change 0 to 1
        Ex. Not Changed Confirm
            Another teams bot suddenly HITS the arm. It goes flying into an upward position (Value: 1), but due to gravity it comes back down less than x seconds later. It wouldn't be logical to change the value in this case.

    */
    @AutoLogOutput
    private ArmPosition targetPosition = ArmPosition.START; //The target position we want the arm to be in. We set this to the start position when its first declared.
    @AutoLogOutput
    private boolean hasCoral = false; //Variable to test: Does the arm have a coral?
    @AutoLogOutput
    private boolean hasAlgae = false; //Variable to test: Does the arm have a algae?

    private SysIdRoutine sysId;//------------------------------------------------------------------------------------------------------------------------ 

    /**
     * Creates a new Arm subsystem.
     * 
     * @param io The IO implementation for the arm.
     */
    public Arm(ArmIO io) {
        this.io = io;

        pivotDisconnectedAlert = new Alert("Disconnected arm pivot motor.", AlertType.kError); //Sends an error that the arm pivot motor is disconnected
        algaeDisconnectedAlert = new Alert("Disconnected arm algae motor.", AlertType.kError);//Sends an error that the arm algae motor is disconnected
        coralDisconnectedAlert = new Alert("Disconnected arm coral motor.", AlertType.kError);//Sends an error that the arm coral motor is disconnected
        pivotEncoderDisconnectedAlert = new Alert("Disconnected arm pivot encoder.", AlertType.kError); //Sends an error that the arm pivot encoder is disconnected
        pivotSkippingAlert = new Alert("Arm Pivot Skipping", AlertType.kWarning); //Sends a warning that the arm pivot motor is skipping -> Isn't moving properly or smoothly due to certain reasons

        coralDebouncer = new Debouncer(0.1); //The time we set for a value to be changed when handling coral (this is in seconds).
        algaeCurrentDebouncer = new Debouncer(0.75, DebounceType.kRising); //The time we set for a value to be changed when handling algae. The debouncing type of kRising is for when the value turns from false to true.
//------------------------------------------------------------------------------------------------------------------------ 
        sysId = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.per(Second).of(0.35),
                        Volts.of(1),
                        Seconds.of(5),
                        state -> Logger.recordOutput("Arm/SysIdState", state.toString())),
                new SysIdRoutine.Mechanism(
                        volts -> runCharacterization(volts.in(Volts)), null, this));
    }
//------------------------------------------------------------------------------------------------------------------------ 
    /**
     * Updates the inputs of the arm and logs them.
     */
    @Override
    /*
    This will execute code repeatedly at a set interval so its typically for renewing inputs/data gathered.
    */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);

        // If the pivot is skipping, set the alert to true
        if (Math.abs(inputs.pivotPositionDeg-inputs.pivotEncoderPositionDeg) > ArmConstants.pivotSkipTolerance) pivotSkippingAlert.set(true);
        /* If the absolute difference between where the robot's pivot is at (degree wise) and where the robot thinks its pivot is at is greater than a set constant
        then the pivot is skipping. (Since its going to be inaccurate and going to mistake certain actions) So set the pivotSkippingAlert to true.

        */
        // If the pigeon and pivot are both below the sync velocity tolerance, sync the pigeon with the pivot and set the alert to false
        Logger.recordOutput("Arm/SyncPigeon", false);
        if (inputs.pivotVelocityDegPerSec < ArmConstants.pivotSyncVelocityTolerance && inputs.pivotEncoderVelocityDegPerSec < ArmConstants.pivotSyncVelocityTolerance && isFree() && isAtPosition(ArmPosition.LOAD)) {
            syncPigeon();
        }
    //Set the...
        pivotDisconnectedAlert.set(!inputs.pivotConnected); //pivotDiconnectedAlert
        algaeDisconnectedAlert.set(!inputs.algaeConnected); //AlgaeDisconnectedALert
        coralDisconnectedAlert.set(!inputs.coralConnected); //CoralDisconnected
        pivotEncoderDisconnectedAlert.set(!inputs.pivotEncoderConnected); //PivotEncoderConnected
    //...to the negation (opposite) of if our most recent inputs says its connected or not (we can't just do if its disconnected or not because that's not a built in method)
    }

    /**
     * Sets the arm control to the desired position.
     * 
     * @param position The desired position to set the arm to.
     */
    public void setArmPosition(ArmPosition position) {
        io.setPivotClosedLoop(Rotations.convertFrom(position.value, Degrees)); //------------------------------------------------------------------------------------------------------------------------ 
        /*
        A closed loop means we're using a PID Controller which will adjust things like velocity, direction, acceleration, etc 
        based off the current condition of the robot. We set the value we're trying to achieve and it uses the situation from io to acheive that value. 
        */
        targetPosition = position; //target position is equal to our desired position
    }

    /**
     * Sets the output of the coral wheels to the configured voltage and selected
     * direction including a selector to run slower.
     * 
     * @param inout The direction selector: True to intake, false to outtake.
     * @param slow  The speed selector: True to run slower, false to run at full speed.
     */
    public void setCoralWheels(boolean inout, boolean slow) {
        var output = (inout ? 1 : -1) * (slow ? 0.75 : 1) * ArmConstants.coralVoltage;
        /*
        If inout is true, meaning we're intaking, then output is a positive #. Else its negative. 
        If we want it to run slower, slow == true, then the value is 75% of normal. Else it runs normally.
        The variable output is the product of inout, slow, and a set constant of voltage. 
        (If it runs slower we need less voltage) (Negative voltage reverses motor direction since the difference in electrical potential between point 1 and 2 is reversed )
        */
        io.setCoralVoltage(output); //Set output to our io 
        Logger.recordOutput("Arm/CoralVoltage", output); //Record our voltage in the logs
    }

    /**
     * Sets the output of the coral wheels to the configured voltage and selected
     * direction.
     * 
     * @param inout The direction selector: True to intake, false to outtake.
     */
    public void setCoralWheels(boolean inout) { //YOU CAN HAVE A METHOD WITH THE SAME NAME PARAMETERS JUST NEED TO BE DIFFERENT!!!
        setCoralWheels(inout, false);
        /*Similar to the method above but doesn't give an option for controlling the speed and automatically sets it to false.
        This allows for more general use and certain parts of the robot which aren't capable of changing speeds set their voltages.
        */
    }

    /**
     * Sets the output of the coral wheels to the configured voltage to hold a coral in place.
     */
    public void holdCoralWheels() {
        io.setCoralVoltage(ArmConstants.coralHoldVoltage); //Set value which can hold a coral in place in the arm. Since due to gravity it'll fall downwards, so we need to counteract with the same amount of force to keep it in place
        Logger.recordOutput("Arm/CoralVoltage", ArmConstants.coralHoldVoltage); //Record our voltage (holdVoltage) in the logs
    }


    /**
     * Sets the output of the coral wheels to zero to stop them.
     */
    public void stopCoralWheels() {
        io.setCoralVoltage(0); //0 means no power so the wheels don't do anything
        Logger.recordOutput("Arm/CoralVoltage", 0); //Record our voltage (0) in the logs
    }

    /**
     * Sets the output of the algae wheels to the configured voltage and selected
     * direction.
     * 
     * @param inout The direction selector: True to intake, false to outtake.
     */
    public void setAlgaeWheels(boolean inout) { //Same as for coral. Good example of a part of the robot without the capability to do certain actions (like slowing down)
        var output = (inout ? 1 : -1) * ArmConstants.algaeVoltage; 
        /*
        If inout is true, meaning we're intaking, then output is a positive #. Else its negative. 
        The variable output is the product of inout and a set constant of voltage. 
        (Negative voltage reverses motor direction since the difference in electrical potential between point 1 and 2 is reversed )
        */
        Logger.recordOutput("Arm/AlgaeVoltage", output);  //Set output to our io 
        io.setAlgaeVoltage(output); //Record our voltage in the logs
    }

    /**
     * Sets the output of the algae wheels to the configured voltage to hold algae in place.
     */
    public void holdAlgaeWheels() {  //Same as for coral.
        io.setAlgaeVoltage(ArmConstants.algaeHoldVoltage);//Set value which can hold a algae in place in the wheels. Since due to gravity it'll fall backwards, so we need to counteract with the same amount of force to keep it in place
        Logger.recordOutput("Arm/AlgaeVoltage", ArmConstants.algaeHoldVoltage);//Record our voltage (holdVoltage) in the logs
    }

    /**
     * Sets the output of the coral wheels to zero to stop them.
     */
    public void stopAlgaeWheels() {  //Same as for coral.
        io.setAlgaeVoltage(0);//0 means no power so the wheels don't do anything
        Logger.recordOutput("Arm/AlgaeVoltage", 0);//Record our voltage (0) in the logs
    }

    /**
     * Sets the coral state to the specified value.
     * 
     * @param has The state of the coral.
     */
    public void setCoralState(boolean has) {
        hasCoral = has;
    }

    /**
     * Sets the algae state to the specified value.
     * 
     * @param has The state of the algae.
     */
    public void setAlgaeState(boolean has) {
        hasAlgae = has;
    }
    
    /**
     * Returns the state of the coral.
     * 
     * @return The state of the coral.
     */
    @AutoLogOutput
    public boolean hasCoral() {
        return coralDebouncer.calculate(inputs.sensorDistanceMillimeters < ArmConstants.minSensorDistance); 
        /* coralDebouncer = new Debouncer(0.1)
        Track the amount of time the distance the sensor senses is less than the distance we've set (that means something is blocking it aka coral piece).
        If its longer than 0.1 seconds than its long enough to be certain that there is coral, return true, else we return false or that there is no coral.

        https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/filter/Debouncer.html#calculate(boolean) 
        */

    }

    /**
     * Returns the state of the algae.
     * 
     * @return The state of the algae.
     */
    public boolean hasAlgae() {
        return hasAlgae;
    }
//------------------------------------------------------------------------------------------------------------------------ 
    @AutoLogOutput
    public boolean grabbedAlgae() {
        return algaeCurrentDebouncer.calculate(inputs.algaeCurrent > ArmConstants.algaeGrabCurrent);
    }
//------------------------------------------------------------------------------------------------------------------------ 
    @AutoLogOutput
    public boolean hasCoralLoaded() {
        return hasCoral && targetPosition == ArmPosition.HOLD && isAtPosition();
        /*
        Return the value true or false of whether or not our coral is loaded
        We need to consider two things
            1. Do we even have a coral? 
                -Solved by hasCoral 
            2. Are we holding the coral aka we've already loaded and are on the move (but not scoring)?
                -The targetPosition is hold and we are truly at this position (isAtPosition)

        */
    }

    /**
     * Returns the stored target position of the arm.
     * @return The target position of the arm.
     */
    public ArmPosition getTargetPosition() { 
        return targetPosition;
    }

    /**
     * Returns the current position of the arm.
     * @return The current angle in degrees.
     */
    public double getArmAngle() {
        return inputs.pivotPositionDeg;
    }

    /**
     * Returns true if the arm is within the configured tolerance of the stored
     * target position.
     * @return True if the arm is at the target position, false otherwise.
     */
    @AutoLogOutput(key = "Arm/AtTargetPosition")
    public boolean isAtPosition() {
        return isAtPosition(targetPosition);
    }

    /*
     * Returns true if the arm is within the configured tolerance of the desired
     * position.
     * @param position The desired position to check against.
     * @return True if the arm is at the desired position, false otherwise.
     */
    public boolean isAtPosition(ArmPosition position) {
        return Math.abs(inputs.pivotPositionDeg - position.value) < ArmConstants.pivotTolerance;
        /*
        Return true if the absolute difference between the desired position and the actual position is less than a set range.
        Our robot can be off by a little bit, since factors like wobbling exist, but it can't be off too much to the point where its incorrect.
        We need to find that spot in between and determine if our current position is in that in between spot! Else return false.
        */
    }
    
    @AutoLogOutput
    public boolean isFree() { //Is this subsystem being used to do anything?
        return this.getCurrentCommand() == null; //If its not (null) then return true, if it is then return false
    }

    @AutoLogOutput
    public String current() { //If our subsystem IS being used to do something then we want to know what, right?
        return this.getCurrentCommand() != null ? this.getCurrentCommand().getName() : "NONE"; 
        /*If our current command is not nothing (null) then get our commands name. 
        Else our current command is not not nothing (in short nothing), then it doesn't have a name and we return None.
        */
    }

    /** 
     * Resets the internal arm position in control assuming it is in its starting configuration.
     * DO NOT CALL THIS OUTSIDE OF TESTING OR THE START OF A MATCH. Or else it will do something wack, since it assumes certain conditions.
     * Ex) If you assumed that your Math test was on Algebra, and you studied that way, but was actually on Geometry, then you might fail.
     */
    public void resetState() {
        io.resetState();
        setArmPosition(ArmPosition.START); 
    }

    /**
     * Syncs the pigeon with the arm pivot encoder.
    The Pigeon (2.0) is a type of hardware on the robot that is the next evolution in the family of Pigeon IMUs. 
    An IMU stands for inertial measurement unit and is a electronic device which measures force, angle, and orientation of an object.
    We want to align the pigeon with our pivot encoder or get them on the same page.
    */
    public void syncPigeon() {
        io.syncPigeon(); 
        pivotSkippingAlert.set(false);  //The pivot isn't going to be skipping since we've just given it new data
        Logger.recordOutput("Arm/SyncPigeon", true); //Record that the pigeon is synced
    }

    /** 
     * Runs the characterization routine for the arm pivot.
     * 
     * @param volts The voltage to run the characterization at.
     */

    //Characterization is a informal name for system identification
    public void runCharacterization(double volts) {
        io.setPivotOpenLoop(volts); //We set an open loop because we aren't trying to use a PID controller to slowly shift values to our desired value. We want to know the raw result.
    }

    /** Returns a command to run a dynamic test in the specified direction. */
    /* sysId stands for System Identification. Its the way we determine how a certain mechanism works by putting in inputs and collecting outputs.
    We usually use voltage as input and see how it affects our measurements. What input will get us our desired outputs? Can we create an equation to represent this?
    If so how do we start creating and determining values for our equation?
    The direction can either be backwards or forwards and typically we want to do forwards then backwards (resets the position -> saves time)
    */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        /*
        Quasistatic means that we are gradually increasing the voltage.
        This minimizes any potential acceleration forces, so its ONLY measuring the voltage's effects.
        */
        return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.quasistatic(direction));
    }

    /** Returns a command to run a dynamic test in the specified direction. */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        /*
        Dynamic means that we are giving the mechanism a constant voltage from the start.
        This basically applies full power to see how the mechanism may react with external forces like acceleration.
        */
        return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
    }
}
