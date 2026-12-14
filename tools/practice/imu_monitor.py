#!/usr/bin/env python3
"""看机身姿态和晃动：实时打印 roll/pitch 和角速度，Ctrl-C 时打印整段的峰值统计。

  python3 imu_monitor.py                 # 实时看
  python3 imu_monitor.py --csv run1.csv  # 同时存成表格，之后可以用 Excel / Python 画图

只订阅 /trunk_imu（比赛允许用的话题）。
  roll  左右歪（正 = 右侧低）      pitch 前后仰（正 = 低头）
  gx/gy 左右晃 / 前后点头的角速度   |a|-g 加速度去掉重力后的大小（落地冲击）
"""
import argparse
import math

import rospy
from sensor_msgs.msg import Imu
from tf.transformations import euler_from_quaternion


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=None, help="把每条数据写进这个 CSV 文件")
    ap.add_argument("--topic", default="/trunk_imu")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("imu_monitor", anonymous=True)
    peak = {"roll": 0.0, "pitch": 0.0, "gx": 0.0, "gy": 0.0, "gz": 0.0, "acc": 0.0}
    state = {"n": 0, "last_print": 0.0, "t0": None}
    f = open(args.csv, "w") if args.csv else None
    if f:
        f.write("sim_time,roll_deg,pitch_deg,gx,gy,gz,acc_minus_g\n")

    def cb(m):
        q = m.orientation
        r, p, _ = euler_from_quaternion([q.x, q.y, q.z, q.w])
        r, p = math.degrees(r), math.degrees(p)
        g = m.angular_velocity
        a = m.linear_acceleration
        acc = abs(math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2) - 9.81)
        t = m.header.stamp.to_sec() or rospy.get_time()
        if state["t0"] is None:
            state["t0"] = t
        for k, v in (("roll", r), ("pitch", p), ("gx", g.x), ("gy", g.y), ("gz", g.z), ("acc", acc)):
            peak[k] = max(peak[k], abs(v))
        state["n"] += 1
        if f:
            f.write("%.4f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f\n" % (t, r, p, g.x, g.y, g.z, acc))
        if t - state["last_print"] >= 0.2:
            state["last_print"] = t
            print("roll %6.1f°  pitch %6.1f°   gx %6.2f  gy %6.2f  gz %6.2f rad/s   |a|-g %5.2f m/s²"
                  % (r, p, g.x, g.y, g.z, acc), end="\r")

    rospy.Subscriber(args.topic, Imu, cb, queue_size=50)

    def summary():
        if f:
            f.close()
        if state["n"] == 0:
            print("\n没收到 %s 的数据。仿真在跑吗？" % args.topic)
            return
        dur = rospy.get_time() - (state["t0"] or 0)
        print("\n\n== 峰值统计（%d 条，约 %.1f 秒仿真时间）==" % (state["n"], dur))
        print("最大 |roll|  %.1f°    最大 |pitch| %.1f°   （摔倒保护在倾斜 60°）" % (peak["roll"], peak["pitch"]))
        print("最大 |gx| %.2f  |gy| %.2f  |gz| %.2f rad/s" % (peak["gx"], peak["gy"], peak["gz"]))
        print("最大 |a|-g  %.2f m/s²（落地冲击、打滑急停时会变大）" % peak["acc"])

    rospy.on_shutdown(summary)
    rospy.spin()


if __name__ == "__main__":
    main()
