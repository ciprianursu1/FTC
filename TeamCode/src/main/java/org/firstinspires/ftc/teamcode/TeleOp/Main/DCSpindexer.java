package org.firstinspires.ftc.teamcode.TeleOp.Main;
import android.graphics.Color;
import android.graphics.pdf.PdfRenderer;

import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.opencv.ml.EM;

import java.util.Arrays;

public class DCSpindexer {
    final double TICKS_PER_REV = 384.5;
    final double TICKS_PER_120 = TICKS_PER_REV/3.0;
    public static double SPINDEXER_SPEED = 0.8;
    final double TRANSFER_UP = 0.02;
    final double TRANSFER_DOWN = 0.32;
    final double GREEN_MIN = 140;
    final double GREEN_MAX = 175;
    final double PURPLE_MIN = 190;
    final double PURPLE_MAX = 250;
    final int CONFIDENCE_THRESHOLD = 1;
    public enum ArtifactColor{
        PURPLE,GREEN,EMPTY
    }
    private enum SpindexerState{
        IDLE,
        ROTATING_TO_EMPTY,
        WAITING_FOR_OBJECT,
        CLASSIFYING,
        ROTATING_TO_OUTTAKE,
        TRANSFERRING
    }
    ArtifactColor[] slotColors = {ArtifactColor.EMPTY,ArtifactColor.EMPTY,ArtifactColor.EMPTY};
    SpindexerState state = SpindexerState.ROTATING_TO_EMPTY;
    int targetPosition = 0;
    int currentPosition = 0;
    double delay = 0;
    boolean transferUp = false;
    boolean readyToShoot = false;
    boolean rotating = false;
    boolean enabledSorting = false;
    int currentSlot = 0;
    int targetSlot = 0;
    int motifIndex = 0;
    int lastError = 0;
    double errorSum = 0;
    int tickOffset = 0;
    public static double kP = 0.003;
    public static double kI = 0.001;
    public static double kD = 0.00002;
    public static double kV = 0.0001;
    public static double kA = 0.000015;
    public static double kS = 0;
    public static double MAX_VELOCITY_TICKS_PER_SECOND = 1800;
    public static double MAX_ACCEL_TICKS_PER_SECOND = 8000;
    public static double TRANSFER_CANCEL_DELAY_MS = 300;
    public static double TRANSFER_UP_DELAY_MS = 200;
    public static double TRANSFER_DOWN_DELAY_MS = 250;
    public static double INTEGRAL_RESET_DEADBAND = 1;
    public static double integralMin = -20;
    public static double integralMax = 20;
    int pidError = 0;
    int pidDerivative = 0;
    double pidOutput = 0;
    double pidVelocityFeedforward = 0;
    double pidAccelerationFeedforward = 0;
    double pidFrictionFeedforward = 0;
    double pidTotalFeedforward = 0;
    double pidTargetVelocity = 0;
    double pidTargetAcceleration = 0;
    double pidActualVelocity = 0;
    double pidVelocityError = 0;
    boolean pidIntegralResetOnDeadband = false;
    long lastPidTimestampNs = 0;
    public boolean requestingOuttake = false;
    boolean lastDelayActive = false;
    boolean outtakeFinished = false;
    Telemetry telemetry;
    DcMotorEx spindexer;
    Servo transfer;
    RevColorSensorV3[] colorSensors = new RevColorSensorV3[3];
    int[] purpleConfidence = new int[3];
    int[] greenConfidence = new int[3];
    int[] emptyConfidence = new int[3];
    ArtifactColor[] motif = {ArtifactColor.PURPLE,ArtifactColor.PURPLE,ArtifactColor.GREEN};
    ElapsedTime time = new ElapsedTime();
    boolean preOuttakeOffsetDone = false;

    public DCSpindexer(HardwareMap hwMap, String sensor1Name , String sensor2Name, String sensor3Name, String motorName, String servoName, Telemetry telemetry){
        spindexer = hwMap.get(DcMotorEx.class,motorName);
        transfer = hwMap.get(Servo.class,servoName);
        colorSensors[0] = hwMap.get(RevColorSensorV3.class,sensor1Name);
        colorSensors[1] = hwMap.get(RevColorSensorV3.class,sensor2Name);
        colorSensors[2] = hwMap.get(RevColorSensorV3.class,sensor3Name);
        this.telemetry = telemetry;
    }
    public void init(boolean isAuto){
        for(int i = 0; i < 3; i++) {
            colorSensors[i].setGain(5);
        }
        if(isAuto) {
            spindexer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        spindexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        spindexer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setDirection(Servo.Direction.REVERSE);
        transfer.setPosition(TRANSFER_DOWN);
        Arrays.fill(slotColors,ArtifactColor.EMPTY);
        Arrays.fill(purpleConfidence,0);
        Arrays.fill(greenConfidence,0);
        Arrays.fill(emptyConfidence,0);
    }
    public void setInventory(ArtifactColor[] inventory){
        slotColors = inventory;
    }
    public void setOffset(int offset){
        tickOffset = offset;
    }
    public void setMotif (int tagID){
        switch (tagID){
            case 21:
                motif = new ArtifactColor[]{ArtifactColor.GREEN,ArtifactColor.PURPLE,ArtifactColor.PURPLE};
                break;
            case 22:
                motif = new ArtifactColor[]{ArtifactColor.PURPLE,ArtifactColor.GREEN,ArtifactColor.PURPLE};
                break;
            case 23:
                motif = new ArtifactColor[]{ArtifactColor.PURPLE,ArtifactColor.PURPLE,ArtifactColor.GREEN};
                break;
        }
    }
    public void requestOuttake(){
        requestingOuttake = true;
    }
    public void cancelOuttake(){
        requestingOuttake = false;
    }
    private void startDelay(double ms){
        delay = ms;
        time.reset();
    }
    private boolean delayActive(){
        return time.milliseconds() < delay;
    }
    public void setReady(boolean ready){
        readyToShoot = ready;
    }
    public boolean isReady() {
        return readyToShoot;
    }
    public boolean spindexerFull(){
        for (int i = 0; i < 3; i++) {
            if (slotColors[i] == ArtifactColor.EMPTY) return false;
        }
        return true;
    }
    public boolean spindexerEmpty(){
        for (int i = 0; i < 3; i++) {
            if (slotColors[i] != ArtifactColor.EMPTY) return false;
        }
        return true;
    }
    public void enableSorting(boolean enable){
        enabledSorting = enable;
    }
    private int findSlotForColor(ArtifactColor color) {
        if(enabledSorting) {
            for (int i = 0; i < 3; i++) {
                if (slotColors[i] == color)
                    return i;
            }
        }
        for (int i = 0; i < 3; i++) {
            if (slotColors[i] != ArtifactColor.EMPTY)
                return i;
        }
        return -1;
    }
    private ArtifactColor getColor(RevColorSensorV3 sensor) {
        NormalizedRGBA color = sensor.getNormalizedColors();
        float[] hsvValues = new float[3];
        Color.colorToHSV(color.toColor(),hsvValues);
        double h = hsvValues[0];
        double s = hsvValues[1];
        if (s < 0.1) return ArtifactColor.EMPTY;
        if (h > GREEN_MIN && h < GREEN_MAX) return ArtifactColor.GREEN;
        else if (h > PURPLE_MIN && h < PURPLE_MAX) return ArtifactColor.PURPLE;
        else return ArtifactColor.EMPTY;
    }
    private void shiftSlotsRight(int times) {
        for (int t = 0; t < times; t++) {
            ArtifactColor temp = slotColors[2];
            slotColors[2] = slotColors[0];
            slotColors[0] = slotColors[1];
            slotColors[1] = temp;
        }
    }

    private void shiftSlotsLeft(int times) {
        for (int t = 0; t < times; t++) {
            ArtifactColor temp = slotColors[1];
            slotColors[1] = slotColors[0];
            slotColors[0] = slotColors[2];
            slotColors[2] = temp;
        }
    }

    private void rotateToSlot(int slot) {
        targetSlot = slot;

        int delta = (targetSlot) % 3;
        int moveTicks = 0;

        if (delta == 1) {
            moveTicks = -(int) TICKS_PER_120;
        }
        else if (delta == 2) {
            moveTicks = (int) TICKS_PER_120;
        }

        targetPosition += moveTicks;
        rotating = true;
        resetPID();
    }
    private void resetPID() {
        lastError = 0;
        errorSum = 0;
        pidIntegralResetOnDeadband = false;
        pidTargetVelocity = 0;
        pidTargetAcceleration = 0;
        pidVelocityFeedforward = 0;
        pidAccelerationFeedforward = 0;
        pidFrictionFeedforward = 0;
        pidTotalFeedforward = 0;
        lastPidTimestampNs = 0;
    }
    private void updateSpindexerPID(int targetPosition) {
        currentPosition = spindexer.getCurrentPosition() + tickOffset;
        int error = targetPosition - currentPosition;
        long now = System.nanoTime();
        double dt = lastPidTimestampNs == 0 ? 0 : (now - lastPidTimestampNs) / 1_000_000_000.0;
        lastPidTimestampNs = now;

        int derivative = error - lastError;
        pidError = error;
        pidDerivative = derivative;
        lastError = error;
        pidIntegralResetOnDeadband = Math.abs(error) <= INTEGRAL_RESET_DEADBAND;
        if (pidIntegralResetOnDeadband) {
            errorSum = 0;
        } else {
            errorSum += error;
            errorSum = Math.max(integralMin, Math.min(integralMax, errorSum));
        }

        pidActualVelocity = spindexer.getVelocity();
        double previousTargetVelocity = pidTargetVelocity;
        pidTargetVelocity = getProfiledTargetVelocity(error, dt);
        pidTargetAcceleration = dt > 0 ? (pidTargetVelocity - previousTargetVelocity) / dt : 0;
        pidVelocityError = pidTargetVelocity - pidActualVelocity;
        pidVelocityFeedforward = pidTargetVelocity * kV;
        pidAccelerationFeedforward = pidTargetAcceleration * kA;
        pidFrictionFeedforward = Math.abs(pidTargetVelocity) > 0 ? Math.signum(pidTargetVelocity) * kS : 0;
        pidTotalFeedforward = pidVelocityFeedforward + pidAccelerationFeedforward + pidFrictionFeedforward;

        double output =
                (error * kP) +
                        (errorSum * kI) +
                        (derivative * kD) +
                        pidTotalFeedforward;

        output = Math.max(-SPINDEXER_SPEED, Math.min(SPINDEXER_SPEED, output));
        pidOutput = output;

        spindexer.setPower(output);
    }
    private double getProfiledTargetVelocity(int error, double dt) {
        if (Math.abs(error) <= POSITION_TOLERANCE) return 0;

        double maxVelocity = Math.max(0, MAX_VELOCITY_TICKS_PER_SECOND);
        double maxAccel = Math.max(0, MAX_ACCEL_TICKS_PER_SECOND);
        double velocityLimit = maxVelocity;
        if (maxAccel > 0) {
            velocityLimit = Math.min(maxVelocity, Math.sqrt(2.0 * maxAccel * Math.abs(error)));
        }

        double desiredVelocity = Math.signum(error) * velocityLimit;
        if (dt <= 0 || maxAccel <= 0) return desiredVelocity;

        double maxDelta = maxAccel * dt;
        double delta = desiredVelocity - pidTargetVelocity;
        delta = Math.max(-maxDelta, Math.min(maxDelta, delta));
        return pidTargetVelocity + delta;
    }
    public static double POSITION_TOLERANCE = 1;
    int notBusyConfidence = 0;
    final int BUSY_THRESHOLD = 5;
    private boolean spindexerAtTarget() {
        if (delayActive()){
            notBusyConfidence = 0;
            return false;
        }
        if (Math.abs(targetPosition - currentPosition) > POSITION_TOLERANCE){
            notBusyConfidence = 0;
            return false;
        }
        notBusyConfidence++;
        return notBusyConfidence > BUSY_THRESHOLD;
    }
    public void updateInventory(){
        for (int i = 0; i < 3; i++) {
            slotColors[i] = getColor(colorSensors[i]);
        }
    }

    public void update() {
        currentPosition = spindexer.getCurrentPosition();
        boolean delayNow = delayActive();
        if (lastDelayActive && !delayNow) {
            rotating = false; // allow new movement after delay
        }

        lastDelayActive = delayNow;
        if (delayNow){
            resetPID();
            updateSpindexerPID(currentPosition);
            return;
        }
        updateSpindexerPID(targetPosition);
        sendTelemetry();
        switch (state) {
            case IDLE:
                break;
            case ROTATING_TO_EMPTY:
                for (RevColorSensorV3 sensor : colorSensors) {
                    if (sensor instanceof SwitchableLight) {
                        ((SwitchableLight) sensor).enableLight(false);
                    }
                }
                if(!requestingOuttake) {
                    if (!rotating) {
                        for (int i = 0; i < 3; i++) {
                            if (slotColors[i] == ArtifactColor.EMPTY) {
                                rotateToSlot(i);
                                break;
                            }
                        }
                    }

                    if (spindexerAtTarget()) {
                        if(outtakeFinished){
                            updateInventory();
                            outtakeFinished = false;
                        }
                        if(slotColors[1] == ArtifactColor.EMPTY || slotColors[2] == ArtifactColor.EMPTY) {
                            int delta = (targetSlot + 3) % 3;

                            if (delta == 1) {
                                shiftSlotsRight(1);
                            } else if (delta == 2) {
                                shiftSlotsLeft(1);
                            }
                        }
                        rotating = false;
                        state = SpindexerState.WAITING_FOR_OBJECT;
                        preOuttakeOffsetDone = false;
                    }
                } else {
                    if(spindexerAtTarget()) {
                        if(slotColors[1] == ArtifactColor.EMPTY || slotColors[2] == ArtifactColor.EMPTY) {
                            int delta = (targetSlot + 3) % 3;

                            if (delta == 1) {
                                shiftSlotsRight(1);
                            } else if (delta == 2) {
                                shiftSlotsLeft(1);
                            }
                        }
                        if (spindexerEmpty()) {
                            requestingOuttake = false;
                            break;
                        }
                        if (!preOuttakeOffsetDone) {
                            targetPosition += (int) ((TICKS_PER_REV / 2.0) - TICKS_PER_REV/60.0);
                            preOuttakeOffsetDone = true;
                        }
                        int nextSlot = findSlotForColor(motif[0]);
                        if (nextSlot != -1) {
                            rotateToSlot(nextSlot);
                            state = SpindexerState.ROTATING_TO_OUTTAKE;
                            preOuttakeOffsetDone = false;
                            transferUp = true;
                        }
                    }

                }
                break;
            case CLASSIFYING:
                if(!spindexerFull()) {
                    // Turn LEDs on
                    for (RevColorSensorV3 sensor : colorSensors) {
                        if (sensor instanceof SwitchableLight) {
                            ((SwitchableLight) sensor).enableLight(true);
                        }
                    }

                    boolean classified = false;
                    int i = 0;
                    ArtifactColor reading = getColor(colorSensors[i]);

                    // Update confidence counters
                    if (reading == ArtifactColor.PURPLE) {
                        purpleConfidence[i]++;
                        greenConfidence[i] = 0;
                        emptyConfidence[i] = 0;
                    } else if (reading == ArtifactColor.GREEN) {
                        purpleConfidence[i] = 0;
                        greenConfidence[i]++;
                        emptyConfidence[i] = 0;
                    } else {
                        purpleConfidence[i] = 0;
                        greenConfidence[i] = 0;
                        emptyConfidence[i]++;
                    }

                    // Check confidence threshold
                    if (purpleConfidence[i] >= CONFIDENCE_THRESHOLD) {
                        slotColors[i] = ArtifactColor.PURPLE;
                        classified = true;
                    } else if (greenConfidence[i] >= CONFIDENCE_THRESHOLD) {
                        slotColors[i] = ArtifactColor.GREEN;
                        classified = true;
                    } else if (emptyConfidence[i] >= CONFIDENCE_THRESHOLD) {
                        slotColors[i] = ArtifactColor.EMPTY;
                        classified = true;
                    }

                    // Stay in CLASSIFYING until a color is confirmed
                    if (classified) {
                        Arrays.fill(purpleConfidence, 0);
                        Arrays.fill(greenConfidence, 0);
                        Arrays.fill(emptyConfidence, 0);
                        if (slotColors[0] != ArtifactColor.EMPTY) {
                            state = SpindexerState.ROTATING_TO_EMPTY;
                        }
                    }
                } else {
                    if (!preOuttakeOffsetDone) {
                        targetPosition += (int) (TICKS_PER_REV / 2.0) - 9;
                        preOuttakeOffsetDone = true;
                    }
                }
                    if(requestingOuttake){
                        if (spindexerEmpty()) break;
                        if (!preOuttakeOffsetDone) {
                            targetPosition += (int) (TICKS_PER_REV / 2.0) - 9;
                            preOuttakeOffsetDone = true;
                        }
                        motifIndex = 0;
                        int nextSlot = findSlotForColor(motif[0]);
                        if(nextSlot != -1) {
                            rotateToSlot(nextSlot);
                            transferUp = true;
                            state = SpindexerState.ROTATING_TO_OUTTAKE;
                            preOuttakeOffsetDone = false;
                        }
                    }


                break;
            case WAITING_FOR_OBJECT:
                state = SpindexerState.CLASSIFYING;
                break;
            case TRANSFERRING:

                if(!requestingOuttake) {
                    targetPosition = 0;
                    state = SpindexerState.ROTATING_TO_EMPTY;
                    transfer.setPosition(TRANSFER_DOWN);
                    startDelay(TRANSFER_CANCEL_DELAY_MS);
                    transferUp = false;
                    outtakeFinished = true;
                    break;
                }
                if(transferUp) {
                    if(readyToShoot && spindexerAtTarget()) {
                        transfer.setPosition(TRANSFER_UP);
                        startDelay(TRANSFER_UP_DELAY_MS);
                        transferUp = false;
                        slotColors[0] = ArtifactColor.EMPTY;
                    }
                } else {
                    transfer.setPosition(TRANSFER_DOWN);
                    startDelay(TRANSFER_DOWN_DELAY_MS);
                    int nextSlot = findSlotForColor(motif[motifIndex%2 + 1]);
                    motifIndex++;
                    if(nextSlot != -1) {
                        rotateToSlot(nextSlot);
                        state = SpindexerState.ROTATING_TO_OUTTAKE;
                    } else {
                        requestingOuttake = false;
                        targetPosition = 0;
                        outtakeFinished = true;
                        state = SpindexerState.ROTATING_TO_EMPTY;
                    }
                }
                break;
            case ROTATING_TO_OUTTAKE:
                if (spindexerAtTarget()) {
                    rotating = false;
                    int delta = (targetSlot + 3) % 3;

                    if (delta == 1) {
                        shiftSlotsRight(1);
                    } else if (delta == 2) {
                        shiftSlotsLeft(1);
                    }
                    transferUp = true;
                    state = SpindexerState.TRANSFERRING;

                }
                break;
        }
    }
    private void sendTelemetry() {
        if (telemetry == null) return;

        telemetry.addLine("=== DC Spindexer ===");

        telemetry.addData("State", state);
        telemetry.addData("Current Slot", currentSlot);
        telemetry.addData("Target Slot", targetSlot);
        telemetry.addData("Motor Target", targetPosition);
        telemetry.addData("Motor Pos", spindexer.getCurrentPosition());
        telemetry.addData("Motor Busy", spindexer.isBusy());
        telemetry.addData("PID", "P %.4f I %.4f D %.4f V %.4f A %.4f S %.4f", kP, kI, kD, kV, kA, kS);
        telemetry.addData("PID Integral", "%.2f", errorSum);
        telemetry.addData("PID Integral Reset Deadband", "%.2f / %s", INTEGRAL_RESET_DEADBAND, pidIntegralResetOnDeadband);
        telemetry.addData("Target Velocity", "%.1f ticks/s", pidTargetVelocity);
        telemetry.addData("Target Accel", "%.1f ticks/s/s", pidTargetAcceleration);
        telemetry.addData("Actual Velocity", "%.1f ticks/s", pidActualVelocity);
        telemetry.addData("Velocity Error", "%.1f ticks/s", pidVelocityError);
        telemetry.addData("PID Velocity FF", "%.4f", pidVelocityFeedforward);
        telemetry.addData("PID Accel FF", "%.4f", pidAccelerationFeedforward);
        telemetry.addData("PID Friction FF", "%.4f", pidFrictionFeedforward);
        telemetry.addData("PID Total FF", "%.4f", pidTotalFeedforward);

        telemetry.addData("Requesting Outtake", requestingOuttake);
        telemetry.addData("Ready To Shoot", readyToShoot);
        telemetry.addData("Sorting Enabled", enabledSorting);

        telemetry.addLine("--- Slots ---");
        for (int i = 0; i < 3; i++) {
            telemetry.addData(
                    "Slot " + i,
                    (slotColors[i] == ArtifactColor.PURPLE ? "PURPLE" : slotColors[i] == ArtifactColor.GREEN ? "GREEN" : "EMPTY")
            );
        }

        telemetry.addData("Transfer Servo", transfer.getPosition());
        telemetry.addData("Delay Active", delayActive());
        telemetry.addData("Transfer Delays", "cancel %.0f up %.0f down %.0f", TRANSFER_CANCEL_DELAY_MS, TRANSFER_UP_DELAY_MS, TRANSFER_DOWN_DELAY_MS);
    }
    public void appendPanelsTelemetry(TelemetryManager telemetryM) {
        if (telemetryM == null) return;

        telemetryM.addData("Spindexer Current", currentPosition);
        telemetryM.addData("Spindexer Target", targetPosition);
        telemetryM.addData("Spindexer Error", pidError);
        telemetryM.addData("Spindexer Output", pidOutput);
        telemetryM.addData("Spindexer Error Sum", errorSum);
        telemetryM.addData("Spindexer Integral Reset Deadband", INTEGRAL_RESET_DEADBAND);
        telemetryM.addData("Spindexer Integral Reset Active", pidIntegralResetOnDeadband);
        telemetryM.addData("Spindexer Derivative", pidDerivative);
        telemetryM.addData("Spindexer kP", kP);
        telemetryM.addData("Spindexer kI", kI);
        telemetryM.addData("Spindexer kD", kD);
        telemetryM.addData("Spindexer kV", kV);
        telemetryM.addData("Spindexer kA", kA);
        telemetryM.addData("Spindexer kS", kS);
        telemetryM.addData("Spindexer Target Velocity", pidTargetVelocity);
        telemetryM.addData("Spindexer Target Accel", pidTargetAcceleration);
        telemetryM.addData("Spindexer Actual Velocity", pidActualVelocity);
        telemetryM.addData("Spindexer Velocity Error", pidVelocityError);
        telemetryM.addData("Spindexer Velocity FF", pidVelocityFeedforward);
        telemetryM.addData("Spindexer Accel FF", pidAccelerationFeedforward);
        telemetryM.addData("Spindexer Friction FF", pidFrictionFeedforward);
        telemetryM.addData("Spindexer Total FF", pidTotalFeedforward);
        telemetryM.addData("Spindexer Max Velocity", MAX_VELOCITY_TICKS_PER_SECOND);
        telemetryM.addData("Spindexer Max Accel", MAX_ACCEL_TICKS_PER_SECOND);
        telemetryM.addData("Spindexer Max Power", SPINDEXER_SPEED);
        telemetryM.addData("Spindexer Position Tolerance", POSITION_TOLERANCE);
        telemetryM.addData("Spindexer Transfer Cancel Delay", TRANSFER_CANCEL_DELAY_MS);
        telemetryM.addData("Spindexer Transfer Up Delay", TRANSFER_UP_DELAY_MS);
        telemetryM.addData("Spindexer Transfer Down Delay", TRANSFER_DOWN_DELAY_MS);
    }


}
