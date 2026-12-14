#!/usr/bin/env python3
"""速度网关（练习版，也是正式版的起点）。原理见 docs/08 第 5 章、参数见第 9.3 节。

所有模块把速度发到 /cmd_vel_raw，网关处理后以固定频率发 /cmd_vel：
  1. 限幅：max_vx / max_vx_back / max_vy / max_wz
  2. 组合限幅：|线速度| × |wz| 超过 max_v_times_w 时按比例缩小线速度（保留转向）
  3. 加速度限幅：acc_lim_v（加速）/ dec_lim_v（减速）/ acc_lim_w
  4. 看门狗：watchdog_timeout 秒（仿真时间）没收到新指令，目标改成零
  5. 姿态保护：/trunk_imu 的 roll 或 pitch 超过 tilt_stop 度，目标改成零，直到回落 5° 以下保持 1 秒

参数可以在运行中改，1 秒内生效，例如：
  rosparam set /velocity_gateway/max_vx 0.8
  rosparam set /velocity_gateway/tilt_stop 40      # 上楼梯前放宽
启动：
  python3 velocity_gateway.py                       # 输出到 /cmd_vel（会真的驱动狗）
  python3 velocity_gateway.py _out_topic:=/cmd_vel_test   # 只看效果、不驱动狗
每秒打印一行状态：输入、输出、触发了哪些限制。只用比赛允许的话题。
"""
import math

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from tf.transformations import euler_from_quaternion

DEFAULTS = {
    "max_vx": 0.6, "max_vx_back": 0.2, "max_vy": 0.3, "max_wz": 0.8,
    "max_v_times_w": 0.5,
    "acc_lim_v": 1.0, "dec_lim_v": 1.5, "acc_lim_w": 2.0,
    "watchdog_timeout": 0.3,
    "tilt_stop": 20.0,
    "rate": 20.0,
}


def approach(cur, target, up, down, dt):
    """cur 朝 target 移动：远离 0 时最多变 up*dt，靠近 0 时最多变 down*dt。"""
    lim = up if abs(target) > abs(cur) or cur * target < 0 else down
    step = lim * dt
    return target if abs(target - cur) <= step else cur + math.copysign(step, target - cur)


class Gateway:
    def __init__(self):
        self.p = {}
        self.load_params()
        self.raw = Twist()
        self.last_raw_t = None
        self.out = [0.0, 0.0, 0.0]
        self.tilt = (0.0, 0.0)
        self.tilt_latched = False
        self.tilt_ok_since = None
        self.flags = set()
        self.last_param_t = 0.0
        self.last_status_t = 0.0
        out_topic = rospy.get_param("~out_topic", "/cmd_vel")
        self.pub = rospy.Publisher(out_topic, Twist, queue_size=1)
        rospy.Subscriber(rospy.get_param("~in_topic", "/cmd_vel_raw"), Twist, self.on_raw, queue_size=1)
        rospy.Subscriber("/trunk_imu", Imu, self.on_imu, queue_size=1)
        self.last_t = None
        rospy.loginfo("速度网关：%s -> %s，参数 %s", rospy.get_param("~in_topic", "/cmd_vel_raw"), out_topic, self.p)
        rospy.Timer(rospy.Duration(1.0 / self.p["rate"]), self.tick)  # 仿真时间定时
        rospy.on_shutdown(lambda: self.pub.publish(Twist()))

    def load_params(self):
        for k, v in DEFAULTS.items():
            self.p[k] = float(rospy.get_param("~" + k, v))
            rospy.set_param("~" + k, self.p[k])  # 让 rosparam get 能看到当前值

    def on_raw(self, m):
        self.raw = m
        self.last_raw_t = rospy.get_time()

    def on_imu(self, m):
        q = m.orientation
        r, pch, _ = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.tilt = (math.degrees(r), math.degrees(pch))

    def tick(self, ev):
        now = rospy.get_time()
        if now - self.last_param_t >= 1.0:
            self.last_param_t = now
            self.load_params()
        p = self.p
        dt = 1.0 / p["rate"] if self.last_t is None else max(1e-3, now - self.last_t)
        self.last_t = now
        flags = set()

        # 4. 看门狗
        if self.last_raw_t is None or now - self.last_raw_t > p["watchdog_timeout"]:
            vx = vy = wz = 0.0
            if self.last_raw_t is not None:
                flags.add("看门狗")
        else:
            vx, vy, wz = self.raw.linear.x, self.raw.linear.y, self.raw.angular.z

        # 1. 单项限幅
        lim_vx = max(-p["max_vx_back"], min(p["max_vx"], vx))
        lim_vy = max(-p["max_vy"], min(p["max_vy"], vy))
        lim_wz = max(-p["max_wz"], min(p["max_wz"], wz))
        if (lim_vx, lim_vy, lim_wz) != (vx, vy, wz):
            flags.add("限幅")
        vx, vy, wz = lim_vx, lim_vy, lim_wz

        # 2. 组合限幅：保留转向，缩小线速度
        v = math.hypot(vx, vy)
        if v * abs(wz) > p["max_v_times_w"] and v > 0:
            k = p["max_v_times_w"] / (v * abs(wz))
            vx, vy = vx * k, vy * k
            flags.add("组合限幅")

        # 5. 姿态保护（带回差，避免在阈值附近来回抖）
        tilt = max(abs(self.tilt[0]), abs(self.tilt[1]))
        if tilt > p["tilt_stop"]:
            self.tilt_latched, self.tilt_ok_since = True, None
        elif self.tilt_latched and tilt < p["tilt_stop"] - 5.0:
            self.tilt_ok_since = self.tilt_ok_since or now
            if now - self.tilt_ok_since >= 1.0:
                self.tilt_latched = False
        if self.tilt_latched:
            vx = vy = wz = 0.0
            flags.add("姿态保护")

        # 3. 加速度限幅
        before = list(self.out)
        self.out[0] = approach(self.out[0], vx, p["acc_lim_v"], p["dec_lim_v"], dt)
        self.out[1] = approach(self.out[1], vy, p["acc_lim_v"], p["dec_lim_v"], dt)
        self.out[2] = approach(self.out[2], wz, p["acc_lim_w"], p["acc_lim_w"], dt)
        if [round(a, 4) for a in self.out] != [round(b, 4) for b in (vx, vy, wz)] and before != self.out:
            flags.add("加速度限幅")

        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = self.out
        self.pub.publish(m)

        self.flags |= flags
        if now - self.last_status_t >= 1.0:
            self.last_status_t = now
            r = self.raw
            print("[%.1f] 输入 vx=%.2f vy=%.2f wz=%.2f -> 输出 vx=%.2f vy=%.2f wz=%.2f  倾斜 %.1f°  %s"
                  % (now, r.linear.x, r.linear.y, r.angular.z, *self.out, tilt,
                     "过去 1 秒触发：" + "、".join(sorted(self.flags)) if self.flags else ""), flush=True)
            self.flags = set()


if __name__ == "__main__":
    rospy.init_node("velocity_gateway")
    while not rospy.is_shutdown() and rospy.get_time() == 0.0:
        rospy.sleep(0.1)
    Gateway()
    rospy.spin()
