#!/usr/bin/env python3
"""按指定的"形状"发速度指令，结束或 Ctrl-C 时自动发零速度（不会留下狗一直走）。

用法（先在仿真终端里按 2 再按 6，进入 /cmd_vel 模式）：
  python3 cmd_profile.py --vx 0.4 --duration 8                 # 阶跃：立刻 0.4 m/s，保持 8 秒
  python3 cmd_profile.py --vx 0.6 --mode ramp --acc 1.0        # 斜坡：按 1.0 m/s² 加速到 0.6
  python3 cmd_profile.py --wz 0.6 --duration 10                # 原地转
  python3 cmd_profile.py --vx 0.3 --wz 0.5 --duration 6        # 边走边转
  python3 cmd_profile.py --vx 0.4 --mode sine --period 2       # 速度按正弦来回变（练"指令抖动"）
  python3 cmd_profile.py --vx 0.4 --topic /cmd_vel_raw         # 发给速度网关，而不是直接发给狗

所有时间都是仿真时间。
"""
import argparse
import math

import rospy
from geometry_msgs.msg import Twist


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vx", type=float, default=0.0, help="前进速度 m/s（负数后退）")
    ap.add_argument("--vy", type=float, default=0.0, help="向左横移 m/s（负数向右）")
    ap.add_argument("--wz", type=float, default=0.0, help="向左转 rad/s（负数右转）")
    ap.add_argument("--mode", choices=["step", "ramp", "sine"], default="step")
    ap.add_argument("--acc", type=float, default=1.0, help="ramp 模式的加速度，m/s²；角速度用 2 倍这个值")
    ap.add_argument("--period", type=float, default=2.0, help="sine 模式的周期，秒")
    ap.add_argument("--duration", type=float, default=5.0, help="到达目标后保持多久，秒")
    ap.add_argument("--rate", type=float, default=20.0, help="发布频率 Hz")
    ap.add_argument("--topic", default="/cmd_vel")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("cmd_profile", anonymous=True)
    pub = rospy.Publisher(args.topic, Twist, queue_size=1)

    def send(vx, vy, wz):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
        pub.publish(m)

    def stop():
        for _ in range(5):
            send(0.0, 0.0, 0.0)
            rospy.sleep(0.05)
        print("\n已发零速度。")

    rospy.on_shutdown(stop)

    # 等仿真时钟开始走（use_sim_time 下 /clock 没来之前时间是 0）
    while not rospy.is_shutdown() and rospy.get_time() == 0.0:
        rospy.sleep(0.1)
    rospy.sleep(0.5)  # 给订阅者一点时间连上

    target = (args.vx, args.vy, args.wz)
    if args.mode == "ramp":
        ramp_t = max(abs(args.vx) / args.acc, abs(args.vy) / args.acc, abs(args.wz) / (2 * args.acc))
    else:
        ramp_t = 0.0
    total = ramp_t + args.duration
    t0 = rospy.get_time()
    print("话题 %s，模式 %s，目标 vx=%.2f vy=%.2f wz=%.2f，加速段 %.2f s，保持 %.1f s（仿真时间）"
          % (args.topic, args.mode, *target, ramp_t, args.duration))
    print("开始时仿真时间 %.2f" % t0)

    rate = rospy.Rate(args.rate)
    while not rospy.is_shutdown():
        t = rospy.get_time() - t0
        if t >= total:
            break
        if args.mode == "step":
            k = 1.0
        elif args.mode == "ramp":
            k = 1.0 if ramp_t == 0 else min(1.0, t / ramp_t)
        else:  # sine：在 0 和目标之间来回
            k = 0.5 * (1 - math.cos(2 * math.pi * t / args.period))
        cur = [v * k for v in target]
        send(*cur)
        print("t=%5.2f s  vx=%5.2f vy=%5.2f wz=%5.2f" % (t, *cur), end="\r")
        rate.sleep()
    print("\n结束时仿真时间 %.2f（共 %.2f s）" % (rospy.get_time(), rospy.get_time() - t0))


if __name__ == "__main__":
    main()
