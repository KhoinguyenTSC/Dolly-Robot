package org.firstinspires.ftc.teamcode;

/**
 * Dieu khien 1 "take" quay phim: chay thang theo quy dao S-curve tinh san theo THOI GIAN,
 * nen moi lan chay co cung quang duong, cung thoi gian, cung van toc.
 *
 * Class nay chi co toan (khong dung SDK) de co the test tren may tinh.
 * Thu tu banh trong moi mang: LF, LB, RF, RB. Don vi: met, giay, do.
 */
public class TakeController {

    // ===== THONG SO QUY DAO =====
    public static final double CRUISE_MPS  = 0.385; // 5.0 m trong 15.0 s
    public static final double RAMP_S      = 2.0;   // thoi gian tang toc / giam toc
    public static final double SETTLE_S    = 0.5;   // giu vi tri sau khi ve dich
    public static final double ABORT_STOP_S = 1.0;  // thoi gian dung em khi bam huy

    // ===== HE SO (power tai 12V) - can tune tren xe that =====
    static final double K_S    = 0.06;  // thang ma sat tinh
    static final double K_V    = 0.65;  // power / (m/s)
    static final double K_A    = 0.08;  // power / (m/s^2)
    static final double K_POS  = 1.5;   // power / m sai lech quang duong
    static final double K_VEL  = 0.25;  // power / (m/s) sai lech van toc
    static final double K_SYNC = 2.0;   // dong bo banh truoc-sau (chong troi ngang mecanum)

    static final double HEADING_KP = 0.015;  // power / do
    static final double HEADING_KI = 0.005;  // power / (do*giay)
    static final double HEADING_KD = 0.002;  // power / (do/giay)

    static final double MAX_TURN     = 0.15;
    static final double MAX_SYNC     = 0.08;
    static final double MAX_I        = 0.05;
    static final double MAX_POWER    = 0.60;
    static final double NOMINAL_VOLT = 12.0;

    // Nguong bao loi (ket banh, rut day encoder...)
    static final double FAULT_DISTANCE_M = 0.40;
    static final double FAULT_WHEEL_M    = 0.30;

    private final double distanceM;
    private final double direction;       // +1 tien, -1 lui
    private final double headingTargetDeg;

    private double headingI;
    private double lastTimeS;
    private double refPos, refVel, refAcc;

    private boolean stopping;
    private double stopStartS, stopPos, stopVel;
    private boolean done;
    private String fault;

    public TakeController(double distanceM, double direction, double headingTargetDeg) {
        if (distanceM < CRUISE_MPS * RAMP_S) {
            throw new IllegalArgumentException("Quang duong qua ngan: " + distanceM);
        }
        this.distanceM = distanceM;
        this.direction = Math.signum(direction);
        this.headingTargetDeg = headingTargetDeg;
    }

    public static double durationS(double distanceM) {
        return distanceM / CRUISE_MPS + RAMP_S;
    }

    /** Dung em (giam toc trong ABORT_STOP_S) tu van toc hien tai. */
    public void requestStop(double timeS) {
        if (stopping || done) return;
        sample(timeS);
        stopping = true;
        stopStartS = timeS;
        stopPos = refPos;
        stopVel = refVel;
    }

    /**
     * @param timeS    giay tinh tu luc bat dau take
     * @param pos      quang duong moi banh tu luc bat dau take (m, duong = tien)
     * @param vel      van toc moi banh (m/s, duong = tien)
     * @param yawDeg   goc IMU (duong = quay trai)
     * @param yawRate  toc do quay IMU (do/s)
     * @param voltage  dien ap pin
     * @return power cho 4 banh
     */
    public double[] update(double timeS, double[] pos, double[] vel,
                           double yawDeg, double yawRate, double voltage) {
        double dt = Math.max(0.0, Math.min(timeS - lastTimeS, 0.1));
        lastTimeS = timeS;
        sample(timeS);

        double endS = stopping ? stopStartS + ABORT_STOP_S : durationS(distanceM);
        if (timeS >= endS + SETTLE_S) {
            done = true;
            return new double[4];
        }

        double targetPos = direction * refPos;
        double targetVel = direction * refVel;
        double avgPos = (pos[0] + pos[1] + pos[2] + pos[3]) / 4.0;
        double avgVel = (vel[0] + vel[1] + vel[2] + vel[3]) / 4.0;
        double leftPos = (pos[0] + pos[1]) / 2.0;
        double rightPos = (pos[2] + pos[3]) / 2.0;

        if (!stopping && (Math.abs(targetPos - avgPos) > FAULT_DISTANCE_M
                || Math.abs(pos[0] - pos[1]) > FAULT_WHEEL_M
                || Math.abs(pos[2] - pos[3]) > FAULT_WHEEL_M)) {
            fault = "Banh bi ket / encoder loi";
            done = true;
            return new double[4];
        }

        double common = K_V * targetVel
                + K_A * direction * refAcc
                + K_S * Math.signum(targetVel)
                + K_POS * (targetPos - avgPos)
                + K_VEL * (targetVel - avgVel);

        // Giu huong: correction duong = quay trai
        double headingError = wrapDeg(headingTargetDeg - yawDeg);
        headingI = clip(headingI + HEADING_KI * headingError * dt, MAX_I);
        double turn = clip(HEADING_KP * headingError + headingI - HEADING_KD * yawRate, MAX_TURN);

        double[] power = new double[4];
        double scale = NOMINAL_VOLT / Math.max(voltage, 9.0); // bu dien ap pin
        for (int i = 0; i < 4; i++) {
            boolean left = i < 2;
            double sync = clip(K_SYNC * ((left ? leftPos : rightPos) - pos[i]), MAX_SYNC);
            power[i] = clip((common + (left ? -turn : turn) + sync) * scale, MAX_POWER);
        }
        return power;
    }

    /** Tinh vi tri / van toc / gia toc mong muon (luon duong) tai thoi diem t. */
    private void sample(double t) {
        if (stopping) {
            double s = Math.min(t - stopStartS, ABORT_STOP_S);
            double w = Math.PI / ABORT_STOP_S;
            refPos = stopPos + stopVel / 2.0 * (s + Math.sin(w * s) / w);
            refVel = stopVel / 2.0 * (1.0 + Math.cos(w * s));
            refAcc = -stopVel / 2.0 * w * Math.sin(w * s);
            return;
        }

        double total = durationS(distanceM);
        if (t <= 0.0) {
            refPos = 0.0;
            refVel = 0.0;
            refAcc = 0.0;
        } else if (t < RAMP_S) {
            rampUp(t);
        } else if (t <= total - RAMP_S) {
            refPos = CRUISE_MPS * (t - RAMP_S / 2.0);
            refVel = CRUISE_MPS;
            refAcc = 0.0;
        } else if (t < total) {
            rampUp(total - t); // giam toc = doi xung cua tang toc
            refPos = distanceM - refPos;
            refAcc = -refAcc;
        } else {
            refPos = distanceM;
            refVel = 0.0;
            refAcc = 0.0;
        }
    }

    private void rampUp(double t) {
        double w = Math.PI / RAMP_S;
        refPos = CRUISE_MPS / 2.0 * (t - Math.sin(w * t) / w);
        refVel = CRUISE_MPS / 2.0 * (1.0 - Math.cos(w * t));
        refAcc = CRUISE_MPS / 2.0 * w * Math.sin(w * t);
    }

    public boolean isDone()          { return done; }
    public String getFault()         { return fault; }
    public double getTargetPos()     { return direction * refPos; }
    public double getTargetVel()     { return direction * refVel; }
    public double getHeadingTarget() { return headingTargetDeg; }

    static double wrapDeg(double deg) {
        deg %= 360.0;
        if (deg >= 180.0) deg -= 360.0;
        if (deg < -180.0) deg += 360.0;
        return deg;
    }

    private static double clip(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }
}
