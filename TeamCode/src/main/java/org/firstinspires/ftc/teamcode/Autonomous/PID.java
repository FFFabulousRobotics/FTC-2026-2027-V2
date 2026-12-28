package org.firstinspires.ftc.teamcode.Autonomous;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * PID.java —— 通用 PID 控制器 + 麦轮「从当前位置沿直线走到目标点」。
 *
 * <p>类 <b>PID</b> 本身是通用控制器：输入误差，输出控制量（-outputLimit..outputLimit）。
 * 内部类 <b>StraightDrive</b> 用三个 PID（沿程 / 横向 / 转向）把机器人沿一条直线开到 (x, y)。
 *
 * <p>坐标约定（和本仓库 XDrive 的电机接线一致：四个电机正转都朝前）：
 * <ul>
 *   <li>+y = 车头朝前，+x = 车体向右，单位：英寸</li>
 *   <li>原点 (0,0) 与朝向以 resetPosition() 那一刻为准</li>
 * </ul>
 *
 * <p>用法（写进你的 LinearOpMode，每帧调用一次 moveTo）：
 * <pre>{@code
 * PID.StraightDrive drive = new PID.StraightDrive(hardwareMap, 48.0); // 48 tick/inch 按实测改
 * drive.resetPosition();
 * while (opModeIsActive() && drive.moveTo(24.0, 12.0)) { // true = 还在走，false = 到了
 *     telemetry.addData("x", drive.getX());
 *     telemetry.addData("y", drive.getY());
 *     telemetry.update();
 * }
 * drive.stop();
 * }</pre>
 *
 * <p>定位靠四个电机的编码器做航位推算（dead reckoning）：把每帧的轮子位移分解成
 * 前进 / 横移 / 自转三分量再累加。以后接上 Pinpoint 或 IMU，只要换掉 updateOdometry()
 * 里的 (x, y, heading) 来源、把 headingPid 换成真实角度即可，接口不变。
 */
public class PID {

    // ==================== 1. 通用 PID 控制器 ====================

    private double kP, kI, kD;
    private double integral = 0.0;      // 积分累加项（已经是 kI*e 的累加）
    private double lastError = 0.0;
    private boolean hasLast = false;
    private double integralLimit = 0.3; // 积分项上限，防积分饱和（windup）
    private double outputLimit = 1.0;   // 输出限幅，电机功率是 -1..1

    public PID(double kP, double kI, double kD) {
        this(kP, kI, kD, 1.0);
    }

    public PID(double kP, double kI, double kD, double outputLimit) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.outputLimit = outputLimit;
    }

    public void setGains(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void setIntegralLimit(double integralLimit) {
        this.integralLimit = integralLimit;
    }

    /** 清空积分项和上一次误差：换目标点、重新开始一段运动时必须调用。 */
    public void reset() {
        integral = 0.0;
        lastError = 0.0;
        hasLast = false;
    }

    /**
     * 输入误差（目标 - 当前），返回控制量。
     * 一帧调用一次；增益是按「每帧」标定的，没有乘 dt，FTC 里通常就这么用。
     */
    public double calculate(double error) {
        integral += kI * error;
        if (integral > integralLimit) integral = integralLimit;
        if (integral < -integralLimit) integral = -integralLimit;

        double derivative = hasLast ? (error - lastError) : 0.0;
        lastError = error;
        hasLast = true;

        double out = kP * error + integral + kD * derivative;
        if (out > outputLimit) out = outputLimit;
        if (out < -outputLimit) out = -outputLimit;
        return out;
    }

    // ==================== 2. 直线移动到 (x, y) ====================

    /**
     * 用编码器航位推算定位，用三个 PID 沿直线开到目标点。
     * 每帧调用一次 moveTo(tx, ty)，目标可以中途换（会当成新线段重新开始）。
     */
    public static class StraightDrive {

        private final DcMotorEx lf, rf, lb, rb;
        private final double ticksPerInch;

        // ---- 航位推算状态 ----
        private int lastLf, lastRf, lastLb, lastRb;
        private double x = 0.0, y = 0.0;   // 位置（英寸，起始坐标系）
        private double heading = 0.0;      // 累计偏转（编码器 tick 为单位，右转/顺时间为正）

        // ---- 当前直线段 ----
        private boolean haveSegment = false;
        private double targetX = 0.0, targetY = 0.0;
        private double startX = 0.0, startY = 0.0;      // 这段直线的起点
        private double dirX = 0.0, dirY = 1.0;          // 这段直线的单位方向向量
        private double segmentHeading = 0.0;            // 这段开始时的 heading，作为 0 点

        // ---- 三个 PID ----
        private final PID alongPid;    // 沿直线方向：误差 = 剩余距离（英寸）→ 前进功率
        private final PID lateralPid;  // 垂直直线方向：误差 = 横向偏差（英寸）→ 横移功率
        private final PID headingPid;  // 转向：误差 = 偏航量（tick）→ 旋转功率

        private double tolerance = 0.75; // 到达判定半径（英寸）
        private double minPower = 0.05;  // 沿程最小出力，防止离目标还差一点时被摩擦卡住

        /**
         * @param hardwareMap    OpMode 里的 hardwareMap
         * @param ticksPerInch   每走 1 英寸编码器跳多少 tick（实测：推着车走 10 英寸用
         *                       (末 - 初) / 10 算一下，四个轮子平均）
         */
        public StraightDrive(HardwareMap hardwareMap, double ticksPerInch) {
            lf = hardwareMap.get(DcMotorEx.class, "lf");
            rf = hardwareMap.get(DcMotorEx.class, "rf");
            lb = hardwareMap.get(DcMotorEx.class, "lb");
            rb = hardwareMap.get(DcMotorEx.class, "rb");
            for (DcMotorEx m : new DcMotorEx[]{lf, rf, lb, rb}) {
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // 速度环自己做，不交给 SDK
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setPower(0.0);
            }
            this.ticksPerInch = ticksPerInch;

            // 默认增益是仿真里调过的起点，实车按注释里的顺序再调
            alongPid = new PID(0.06, 0.002, 0.0);    // 调参：kP 从小到大，加到接近目标不冲过头
            lateralPid = new PID(0.08, 0.0, 0.0);    // 只在偏离直线时起作用，太大车子会左右扭
            headingPid = new PID(0.02, 0.0, 0.0);    // 偏 1° 大约 7 tick，0.02 给它 0.14 的旋转功率

            resetPosition();
        }

        // ---------- 对外接口 ----------

        /** 把当前位置记成 (0,0)、朝向记成 0，并重新读取编码器基准。 */
        public void resetPosition() {
            lastLf = lf.getCurrentPosition();
            lastRf = rf.getCurrentPosition();
            lastLb = lb.getCurrentPosition();
            lastRb = rb.getCurrentPosition();
            x = 0.0;
            y = 0.0;
            heading = 0.0;
            haveSegment = false;
            alongPid.reset();
            lateralPid.reset();
            headingPid.reset();
        }

        /** 当前位置（英寸）。 */
        public double getX() { return x; }
        public double getY() { return y; }

        /** 累计偏转（编码器 tick，右转为正）。接上 IMU 后可换成角度。 */
        public double getHeadingTicks() { return heading; }

        public void setTolerance(double toleranceInches) { this.tolerance = toleranceInches; }

        public void setAlongGains(double kP, double kI, double kD) { alongPid.setGains(kP, kI, kD); }
        public void setLateralGains(double kP, double kI, double kD) { lateralPid.setGains(kP, kI, kD); }
        public void setHeadingGains(double kP, double kI, double kD) { headingPid.setGains(kP, kI, kD); }

        /** 停车：四轮出力清零。 */
        public void stop() {
            lf.setPower(0.0);
            rf.setPower(0.0);
            lb.setPower(0.0);
            rb.setPower(0.0);
        }

        /**
         * 每帧调用一次：让机器人沿直线开向 (targetX, targetY)。
         *
         * @return true = 还在走；false = 已经到达（此时已停车，可以接着设下一个目标点）
         */
        public boolean moveTo(double targetX, double targetY) {
            updateOdometry();

            // 目标变了（或第一次调用）→ 开一段新直线：记起点、方向，清空 PID 状态
            if (!haveSegment || targetX != this.targetX || targetY != this.targetY) {
                double dx = targetX - x;
                double dy = targetY - y;
                double dist = Math.hypot(dx, dy);
                if (dist < tolerance) {
                    stop();
                    return false;
                }
                this.targetX = targetX;
                this.targetY = targetY;
                startX = x;
                startY = y;
                dirX = dx / dist;
                dirY = dy / dist;
                segmentHeading = heading;
                alongPid.reset();
                lateralPid.reset();
                headingPid.reset();
                haveSegment = true;
            }

            // ---- 误差 ----
            double dx = this.targetX - x;
            double dy = this.targetY - y;
            double remaining = Math.hypot(dx, dy);
            if (remaining < tolerance) {
                haveSegment = false;
                stop();
                return false;
            }

            // 沿直线方向还剩多远（投影到 dir 上）
            double alongError = dx * dirX + dy * dirY;
            // 横向偏差：机器人在直线的右边为正（垂线方向 v = (dirY, -dirX)）
            double lateralOffset = (x - startX) * dirY - (y - startY) * dirX;

            // ---- 三个 PID 分别算出力 ----
            double alongPower = alongPid.calculate(alongError);
            if (Math.abs(alongPower) < minPower && remaining > tolerance) {
                alongPower = Math.copySign(minPower, alongPower == 0.0 ? 1.0 : alongPower);
            }
            double lateralPower = lateralPid.calculate(-lateralOffset);        // 偏右了就往左修
            double rotatePower = headingPid.calculate(segmentHeading - heading); // 偏转了就往回转

            // ---- 把「沿程 / 横向」投影回车体坐标系（前进 forward，向右 right） ----
            double forward = alongPower * dirY - lateralPower * dirX;
            double right = alongPower * dirX + lateralPower * dirY;

            // ---- 麦轮运动学（与 XDrive 同一套符号约定）----
            double denominator = Math.max(1.0,
                    Math.abs(forward) + Math.abs(right) + Math.abs(rotatePower));
            lf.setPower((forward + right + rotatePower) / denominator);
            rf.setPower((forward - right - rotatePower) / denominator);
            lb.setPower((forward - right + rotatePower) / denominator);
            rb.setPower((forward + right - rotatePower) / denominator);
            return true;
        }

        // ---------- 内部：编码器航位推算 ----------

        private void updateOdometry() {
            int nLf = lf.getCurrentPosition();
            int nRf = rf.getCurrentPosition();
            int nLb = lb.getCurrentPosition();
            int nRb = rb.getCurrentPosition();

            double dLf = nLf - lastLf;
            double dRf = nRf - lastRf;
            double dLb = nLb - lastLb;
            double dRb = nRb - lastRb;
            lastLf = nLf;
            lastRf = nRf;
            lastLb = nLb;
            lastRb = nRb;

            // 与出功率时的符号一一对应：前进四轮同向、右移 lf/rb 正 rf/lb 负、右转 lf/lb 正
            double forwardTicks = (dLf + dRf + dLb + dRb) / 4.0;
            double rightTicks = (dLf - dRf - dLb + dRb) / 4.0;
            double rotateTicks = (dLf - dRf + dLb - dRb) / 4.0;

            x += rightTicks / ticksPerInch;
            y += forwardTicks / ticksPerInch;
            heading += rotateTicks;
        }
    }
}
