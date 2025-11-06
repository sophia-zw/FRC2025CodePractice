package frc.robot.subsystems.arm; //N/A

import org.littletonrobotics.junction.AutoLog; //N/A

public interface ArmIO {
    /**
     * The inputs for the arm subsystem.
     */
    @AutoLog
    public static class ArmIOInputs {
        public boolean pivotConnected = false; //Is the pivotConnected?
        public double pivotPositionDeg = 0; //Where is the pivot at degree wise?
        public double pivotVelocityDegPerSec = 0; //How fast is it moving per second degree wise?
        public double pivotVoltage = 0; //What is the force at which electrons are being pushed through the wire? How much electricity is flowing?
        public double pivotCurrent = 0; //How fast is the electricity flow?
        
        public boolean algaeConnected = false; //Are the algaeWheels connected?
        public double algaeVelocityDegPerSec = 0; //How fast are the wheels moving in degrees per second?
        public double algaeVoltage = 0; //How much electricty is flowing?
        public double algaeCurrent = 0;//How fast is the electricity flow?

        public boolean coralConnected = false; //Are the coralWheels connected?
        public double coralVelocityDegPerSec = 0; //How fast are the wheels moving in degrees per second?
        public double coralVoltage = 0; //How much electricty is flowing?
        public double coralCurrent = 0;//How fast is the electricity flow?

    /*
    Encoders are electronic devices which convert mechanical motion into signals which can be processed. 
    They tell us where the robot thinks its at relative to the field, but can't give absolute data.
    */
        public boolean pivotEncoderConnected = false; //Is the pivot encoder connected?
        public double pivotEncoderPositionDeg = 0; //Where is the position of the pivot that we sense?
        public double pivotEncoderVelocityDegPerSec = 0; //What is the speed of the pivot that we sense?

        public double sensorDistanceMillimeters = 0; //How far or close our sensor detects?
        public boolean laserCANConnected = false; //Is the laserCan connected?
        public int laserCANStatus = 0; //_idk what this is________________________________________________________________________
    }

    /**
     * Updates the inputs of the arm.
     * @param io The inputs object to update.
     */
    public default void updateInputs(ArmIOInputs io) {};

    /**
     * Sets the pivot position to the desired value.
     * @param value The desired position to set the pivot to.
     */
    public default void setPivotClosedLoop(double value) {};
    /*
    Includes the use of a PID controller so as inputs come in the robot can automatically adjust based off them to eventually find a way
    to the desired position.
    */

    public default void setPivotOpenLoop(double value) {};
    /*
    Does not use a PID controller
    */

    /**
     * Sets the algae wheels to the desired voltage.
     * @param value The voltage to set the algae wheels to.
     */
    public default void setAlgaeVoltage(double value) {};

    /**
     * Sets the coral wheels to the desired voltage.
     * @param value The voltage to set the coral wheels to.
     */
    public default void setCoralVoltage(double value) {};

    /**
     * Resets the arm to its starting configuration state.
     */
    public default void resetState() {};

    /**
     * Syncs the arm's internal rotor encoder with pigeon roll data.
     */
    public default void syncPigeon() {};
}
