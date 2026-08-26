package org.firstinspires.ftc.teamcode.TeleOp.Main;

import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Limelight;
import org.firstinspires.ftc.teamcode.Subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.Subsystems.TurretGeometry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp (name = "CipShooter", group = "Alpha")
public class TeleOpCipShooter extends OpMode {
    DCSpindexer spinner;
    DcMotorSimple intake;
    DcMotor front_left;
    DcMotor front_right;
    DcMotor back_left;
    DcMotor back_right;
    Limelight limelight;
    PinpointLocalizer pinpoint;
    Pose startPose;
    Pose pose;
    IMU imu;
    Shooter shooter;
    TelemetryManager telemetryM;
    private static final double Y_OFFSET = 144.0;
    double targetX = 0;
    double targetY = fieldY(144);
    boolean blue = true;
    public static double kP_v = 30.0;
    public static double kI_v = 0.0;
    public static double kD_v = 0.0;
    public static double kF_v = 14.0;
    double turretOffset = 0;
    double spinnerOffset = 0;
    enum IntakeState{
        ON,OFF,REVERSE
    }
//    int lastTag = 0;
    IntakeState intakeState = IntakeState.OFF;
    IntakeState prevIntakeState = IntakeState.OFF;
    Pose velocity = new Pose(0,0,0);
    boolean limelightCorrectionMode = false;
    boolean limelightMotifTargetingEnabled = false;
    int limelightMotifTag = 0;
    double limelightMotifTurretTarget = 0.0;
    double lastVisionCorrectionTime = 0;


    public void init() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        // Initializam shooter-ul
        shooter = new Shooter(hardwareMap,"flywheel","tureta","unghituretaoy");
        shooter.init(telemetry,false);
        spinner = new DCSpindexer(hardwareMap,"Color1","Color2","Color3","spinner","ejector",telemetry);
        spinner.init(false);
        intake = hardwareMap.get(DcMotorSimple.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        front_left = hardwareMap.dcMotor.get("lf");
        front_right = hardwareMap.dcMotor.get("rf");
        back_left = hardwareMap.dcMotor.get("lr");
        back_right = hardwareMap.dcMotor.get("rr");
        pinpoint = new PinpointLocalizer(hardwareMap, Constants.getLocalizerConstants());
        startPose = new Pose(64.3, fieldY(15.74/2.0), Math.toRadians(90));
        pinpoint.setStartPose(startPose);
        double[] pose = PoseStorage.loadPose(hardwareMap.appContext);

        double x = pose[0];
        double y = fieldY(pose[1]);
        double heading = pose[2];
        blue = pose[3] == 1;
        if(blue){
            targetX = RobotConfig.BLUE_PRIMARY_TARGET_X;
        } else {
            targetX = RobotConfig.RED_PRIMARY_TARGET_X;
        }
        int motif = (int) pose[4];
        spinner.setMotif(motif);
        targetY = fieldY(RobotConfig.PRIMARY_TARGET_Y);
        pinpoint.setPose(new Pose(x,y,heading));

        front_right.setDirection(DcMotorSimple.Direction.FORWARD);
        back_right.setDirection(DcMotorSimple.Direction.FORWARD);
        front_left.setDirection(DcMotorSimple.Direction.REVERSE);
        back_left.setDirection(DcMotorSimple.Direction.REVERSE);
        spinner.setMotif(21);
        imu = hardwareMap.get(IMU.class, "imu");
        limelight = new Limelight(hardwareMap.get(Limelight3A.class, "limelight"), imu);
        limelight.init(heading, AngleUnit.RADIANS);
        limelight.changePipeline(RobotConfig.LIMELIGHT_POSITION_PIPELINE, false);
        lastVisionCorrectionTime = getRuntime();
        spinner.updateInventory();
    }
    public void start() {
        lastVisionCorrectionTime = getRuntime();
    }
    public void loop(){
        applyPIDConfig();
        pinpoint.update();
        updateLimelightPositioning();
        pose = pinpoint.getPose();
        velocity = pinpoint.getVelocity();
        Drive();
        updateLimelightMotifTargeting();
        if(spinner.spindexerFull()){
            shooter.enableLauncher();
        } else {
            shooter.disableLauncher();
        }
        shooter.update(pose,velocity,targetX, targetY,spinner.requestingOuttake || limelightMotifTargetingEnabled);
        switch (intakeState){
            case ON:
                intake.setPower(1);
                break;
            case OFF:
                intake.setPower(0);
                break;
            case REVERSE:
                intake.setPower(-1);
                break;
        }
        if(spinner.requestingOuttake){
            spinner.setReady(shooter.isRPMInRange() && shooter.isTurretOnTarget() );
        }
        spinner.update();
        sendPanelsTelemetry();
        if(gamepad2.circleWasPressed()){
            spinner.cancelOuttake();
            if(intakeState == IntakeState.ON){
                intakeState = IntakeState.OFF;
            } else {
                intakeState = IntakeState.ON;
            }
        }
        if(gamepad2.right_trigger > 0.8){
            targetX = blue ? RobotConfig.BLUE_PRIMARY_TARGET_X : RobotConfig.RED_PRIMARY_TARGET_X;
            targetY = fieldY(RobotConfig.PRIMARY_TARGET_Y);
            spinner.requestOuttake();
        } else if (gamepad2.left_trigger > 0.8) {
            targetX = RobotConfig.SECONDARY_TARGET_X;
            targetY = fieldY(RobotConfig.SECONDARY_TARGET_Y);
            spinner.requestOuttake();
        } else {
            spinner.cancelOuttake(); // experimental
        }
        if (gamepad2.cross) {
            if (intakeState != IntakeState.REVERSE) {
                prevIntakeState = intakeState; // remember what we were doing
                intakeState = IntakeState.REVERSE;
            }
        } else {
            // When cross released, return to previous state if we were reversing
            if (intakeState == IntakeState.REVERSE) {
                intakeState = prevIntakeState;
            }
        }
        if(gamepad1.optionsWasPressed() && gamepad1.shareWasPressed()){
            startPose = blue ? new Pose(26,fieldY(276),324) : new Pose(117,fieldY(276),216);
            pinpoint.setPose(startPose);
            imu.resetYaw();
            gamepad1.rumble(100);
        }
        if(gamepad1.psWasPressed()){
            pinpoint.setHeading(Math.toRadians(270));
            gamepad1.rumbleBlips(2);
        }
        if(gamepad2.touchpadWasPressed()){
            spinner.enabledSorting = !spinner.enabledSorting;
            gamepad2.rumbleBlips(spinner.enabledSorting ? 2 : 1);
        }
        if(gamepad1.dpad_up){
            turretOffset += 0.1;
        } else if (gamepad1.dpad_down){
            turretOffset -= 0.1;
        } else if (gamepad1.dpad_left) {
            spinnerOffset += 0.1;
        } else if (gamepad1.dpad_right) {
            spinnerOffset -= 0.1;
        }
        shooter.setTurretAngleOffset(turretOffset);
        spinner.setOffset((int)spinnerOffset);
//        limelightCorrectionMode = gamepad2.left_trigger > 0.5;
    }
    public void stop(){
        setLimelightMotifTargetingEnabled(false);
    }
    private void applyPIDConfig() {
        Shooter.turretKp = TeleOpCipShooterPIDConfig.turretKp;
        Shooter.turretKi = TeleOpCipShooterPIDConfig.turretKi;
        Shooter.turretKd = TeleOpCipShooterPIDConfig.turretKd;
        Shooter.turretKf = TeleOpCipShooterPIDConfig.turretKf;
        Shooter.turretTolerance = TeleOpCipShooterPIDConfig.turretTolerance;
        Shooter.turretIntegralMin = TeleOpCipShooterPIDConfig.turretIntegralMin;
        Shooter.turretIntegralMax = TeleOpCipShooterPIDConfig.turretIntegralMax;
        Shooter.turretMaxPower = TeleOpCipShooterPIDConfig.turretMaxPower;
        Shooter.turretCcwLimitDeg = TeleOpCipShooterPIDConfig.turretCcwLimitDeg;
        Shooter.turretCwLimitDeg = TeleOpCipShooterPIDConfig.turretCwLimitDeg;
        Shooter.turretResetIntegralOnSignChange = TeleOpCipShooterPIDConfig.turretResetIntegralOnSignChange;

        Shooter.kP_v = TeleOpCipShooterPIDConfig.flywheelKp;
        Shooter.kI_v = TeleOpCipShooterPIDConfig.flywheelKi;
        Shooter.kD_v = TeleOpCipShooterPIDConfig.flywheelKd;
        Shooter.kF_v = TeleOpCipShooterPIDConfig.flywheelKf;
        Shooter.launcherEfficiency = Math.max(0.05, TeleOpCipShooterPIDConfig.launcherEfficiency);
        Shooter.launcherEfficiencyDistanceK = TeleOpCipShooterPIDConfig.launcherEfficiencyDistanceK;

        DCSpindexer.kP = TeleOpCipShooterPIDConfig.spindexerKp;
        DCSpindexer.kI = TeleOpCipShooterPIDConfig.spindexerKi;
        DCSpindexer.kD = TeleOpCipShooterPIDConfig.spindexerKd;
        DCSpindexer.kV = TeleOpCipShooterPIDConfig.spindexerKv;
        DCSpindexer.kA = TeleOpCipShooterPIDConfig.spindexerKa;
        DCSpindexer.kS = TeleOpCipShooterPIDConfig.spindexerKs;
        DCSpindexer.MAX_VELOCITY_TICKS_PER_SECOND = TeleOpCipShooterPIDConfig.spindexerMaxVelocity;
        DCSpindexer.MAX_ACCEL_TICKS_PER_SECOND = TeleOpCipShooterPIDConfig.spindexerMaxAccel;
        DCSpindexer.INTEGRAL_RESET_DEADBAND = Math.max(0, TeleOpCipShooterPIDConfig.spindexerIntegralResetDeadband);
        DCSpindexer.integralMin = TeleOpCipShooterPIDConfig.spindexerIntegralMin;
        DCSpindexer.integralMax = TeleOpCipShooterPIDConfig.spindexerIntegralMax;
        DCSpindexer.SPINDEXER_SPEED = TeleOpCipShooterPIDConfig.spindexerMaxPower;
        DCSpindexer.POSITION_TOLERANCE = TeleOpCipShooterPIDConfig.spindexerPositionTolerance;
        DCSpindexer.TRANSFER_CANCEL_DELAY_MS = Math.max(0, TeleOpCipShooterPIDConfig.spindexerTransferCancelDelayMs);
        DCSpindexer.TRANSFER_UP_DELAY_MS = Math.max(0, TeleOpCipShooterPIDConfig.spindexerTransferUpDelayMs);
        DCSpindexer.TRANSFER_DOWN_DELAY_MS = Math.max(0, TeleOpCipShooterPIDConfig.spindexerTransferDownDelayMs);
    }
    private void sendPanelsTelemetry() {
        if (telemetryM == null) return;

        shooter.appendPanelsTelemetry(telemetryM);
        spinner.appendPanelsTelemetry(telemetryM);
        telemetryM.addData("LL Motif Targeting", limelightMotifTargetingEnabled);
        telemetryM.addData("LL Motif Tag", limelightMotifTag);
        telemetryM.addData("LL Motif Turret Target", limelightMotifTurretTarget);
        telemetry.addData("LL Motif Targeting", limelightMotifTargetingEnabled);
        telemetry.addData("LL Motif Tag", limelightMotifTag);
        telemetry.addData("LL Motif Turret Target", "%.2f", limelightMotifTurretTarget);
        telemetryM.update(telemetry);
    }

    private void setLimelightMotifTargetingEnabled(boolean enabled) {
        if (limelightMotifTargetingEnabled == enabled) return;

        limelightMotifTargetingEnabled = enabled;
        if (limelight != null) {
            limelight.changePipeline(
                    enabled ? RobotConfig.LIMELIGHT_MOTIF_PIPELINE : RobotConfig.LIMELIGHT_POSITION_PIPELINE,
                    enabled
            );
        }
        if (!enabled && shooter != null) {
            shooter.clearTurretTargetAngleOverride();
        }
        if (!enabled) {
            limelightMotifTag = 0;
        }
    }

    private void updateLimelightMotifTargeting() {
        if (!limelightMotifTargetingEnabled) return;

        targetX = RobotConfig.MOTIF_X;
        targetY = fieldY(RobotConfig.MOTIF_Y);
        limelightMotifTurretTarget = TurretGeometry.mountedTurretAngleToPoint(
                pose,
                RobotConfig.TURRET_OFFSET_X_METERS,
                RobotConfig.TURRET_OFFSET_Y_METERS,
                RobotConfig.LIMELIGHT_OFFSET_X_METERS,
                RobotConfig.LIMELIGHT_OFFSET_Y_METERS,
                RobotConfig.MOTIF_X,
                fieldY(RobotConfig.MOTIF_Y)
        );
        shooter.setTurretTargetAngleOverride(limelightMotifTurretTarget);

        limelight.setTurretYawOffset(shooter.getCurrentTurretDeg(), AngleUnit.DEGREES);
        limelight.update();
        if (!limelight.isFreshData()) return;

        int tagID = limelight.getTagID();
        if (tagID == 21 || tagID == 22 || tagID == 23) {
            limelightMotifTag = tagID;
            spinner.setMotif(tagID);
        }
    }

    private void updateLimelightPositioning() {
        if (limelightMotifTargetingEnabled || limelight == null) return;

        limelight.setTurretYawOffset(shooter.getCurrentTurretDeg(), AngleUnit.DEGREES);
        limelight.update();
        if (limelight.isFreshData()) {
            pinpoint.setPose(getVisionCorrectedPose(pinpoint.getPose(), shiftedVisionPose(limelight.getPose())));
        }
    }

    private Pose shiftedVisionPose(Pose visionPose) {
        if (visionPose == null) return null;
        return new Pose(visionPose.getX(), fieldY(visionPose.getY()), visionPose.getHeading());
    }

    private static double fieldY(double y) {
        return y - Y_OFFSET;
    }

    private Pose getVisionCorrectedPose(Pose odometryPose, Pose visionPose) {
        if(odometryPose == null || visionPose == null) return odometryPose;
        double dx = visionPose.getX() - odometryPose.getX();
        double dy = visionPose.getY() - odometryPose.getY();
        double distance = Math.hypot(dx, dy);
        double headingError = wrapRadians(visionPose.getHeading() - odometryPose.getHeading());
        if(distance > RobotConfig.VISION_MAX_JUMP_INCHES) return odometryPose;
        if(Math.abs(Math.toDegrees(headingError)) > RobotConfig.VISION_MAX_HEADING_JUMP_DEG) return odometryPose;

        double now = getRuntime();
        double dt = Math.max(now - lastVisionCorrectionTime, 0.02);
        double blendedDx = dx * RobotConfig.VISION_BLEND;
        double blendedDy = dy * RobotConfig.VISION_BLEND;
        double correctionDistance = Math.hypot(blendedDx, blendedDy);
        double maxCorrection = RobotConfig.VISION_MAX_SPEED_INCHES * dt;
        if(correctionDistance > maxCorrection && correctionDistance > 0) {
            double scale = maxCorrection / correctionDistance;
            blendedDx *= scale;
            blendedDy *= scale;
        }
        lastVisionCorrectionTime = now;
        return new Pose(
                odometryPose.getX() + blendedDx,
                odometryPose.getY() + blendedDy,
                wrapRadians(odometryPose.getHeading() + headingError * RobotConfig.VISION_BLEND)
        );
    }

    private double wrapRadians(double angle) {
        angle = (angle + Math.PI) % (2 * Math.PI);
        if (angle < 0) angle += 2 * Math.PI;
        return angle - Math.PI;
    }
    private void Drive() {
        double left_x = gamepad1.left_stick_x;
        double left_y = -gamepad1.left_stick_y;
        double right_x = gamepad1.right_stick_x;

        double front_left_pw  = left_y + left_x + right_x;
        double back_left_pw   = left_y - left_x + right_x;
        double front_right_pw = left_y - left_x - right_x;
        double back_right_pw  = left_y + left_x - right_x;

        double max = Math.max(Math.abs(front_left_pw),
                Math.max(Math.abs(back_left_pw),
                        Math.max(Math.abs(front_right_pw), Math.abs(back_right_pw))));
        if (max > 1.0) {
            front_left_pw  /= max;
            back_left_pw   /= max;
            front_right_pw /= max;
            back_right_pw  /= max;
        }

        front_left.setPower(front_left_pw);
        back_left.setPower(back_left_pw);
        front_right.setPower(front_right_pw);
        back_right.setPower(back_right_pw);
    }
}
