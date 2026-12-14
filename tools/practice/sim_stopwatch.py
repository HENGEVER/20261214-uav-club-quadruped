#!/usr/bin/env python3
"""仿真时间秒表：看着 Gazebo 画面，狗经过起点线按一下回车，经过终点线再按一下。

  python3 sim_stopwatch.py --distance 3.2

每按一次回车记一个点，打印仿真时间、现实时间、和上一点的间隔、实时因子；
给了 --distance 就用第 1、2 个点算速度（以后每两个点算一次）。q 回车退出。
不读任何真值：距离是你按地图已知量给的（起点 y=-3.2 到大门 y=0 是 3.2 m）。
"""
import argparse
import time

import rospy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--distance", type=float, default=None, help="两次回车之间狗走过的已知距离，米")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("sim_stopwatch", anonymous=True, disable_signals=True)
    while rospy.get_time() == 0.0:
        time.sleep(0.1)
    print("仿真时钟已连上。看着画面，按回车记点；q 回车退出。")

    marks = []
    while True:
        try:
            s = input()
        except EOFError:
            break
        if s.strip().lower() == "q":
            break
        sim, wall = rospy.get_time(), time.time()
        marks.append((sim, wall))
        line = "点 %d：仿真 %.2f s" % (len(marks), sim)
        if len(marks) >= 2:
            ds = sim - marks[-2][0]
            dw = wall - marks[-2][1]
            line += "  间隔 仿真 %.2f s / 现实 %.2f s  实时因子 %.2f" % (ds, dw, ds / dw if dw > 0 else 0)
            if args.distance and len(marks) % 2 == 0 and ds > 0:
                line += "  速度 %.3f m/s" % (args.distance / ds)
        print(line)


if __name__ == "__main__":
    main()
