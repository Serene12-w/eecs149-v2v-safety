import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import json
import time


class KobukiCrosswalkController(Node):
    def __init__(self):
        super().__init__('kobuki_crosswalk_controller')

        # 1. 订阅 pi_ros_bridge.py 发布的轨迹话题 & Kobuki 里程计
        self.track_sub = self.create_subscription(
            String, '/pedestrian/tracks', self.tracks_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # 2. 发布速度指令给 Kobuki 底盘 (若需重映射可改为 '/cmd_vel')
        self.cmd_pub = self.create_publisher(Twist, '/commands/velocity', 10)

        # 3. 沙盘几何常量 (匹配 frame_id: "world_b_start", 单位: 米)
        self.STOP_LINE_X = 1.50     # 停车线 (斑马线前 0.5m)
        self.CROSSWALK_X = 2.00     # 斑马线中心 (距起点 200cm)
        self.GOAL_X = 2.50          # 路口尽头终点 (距起点 250cm)

        # 4. 状态变量
        self.bot_x = 0.0
        self.last_msg_time = 0.0
        self.tracks = []

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Kobuki 斑马线控制节点已启动，等待 /pedestrian/tracks 数据...')

    def odom_callback(self, msg):
        self.bot_x = msg.pose.pose.position.x

    def tracks_callback(self, msg):
        try:
            data = json.loads(msg.data)
            self.last_msg_time = time.time()
            self.tracks = data.get('tracks', [])
        except Exception as e:
            self.get_logger().warn(f'JSON 解析失败: {e}')

    def is_valid_pedestrian(self, track):
        """适配雷达端数据结构，过滤有效行人"""
        pos = track.get('pos')
        if pos is None or len(pos) != 2:
            return False

        tracking = track.get('tracking', 'LOST')
        conf = track.get('confidence', {})
        presence = conf.get('presence', 'tentative')

        if tracking in ('LOST', 'EXITED'):
            return False
        if presence == 'tentative' and tracking != 'OBSERVED':
            return False

        return True

    def control_loop(self):
        twist = Twist()

        # 1. 安全看门狗：超过 0.5 秒未收到转发数据则停车
        if time.time() - self.last_msg_time > 0.5:
            self.cmd_pub.publish(twist)
            return

        # 2. 到达终点 (X >= 2.50m) 自动停车
        if self.bot_x >= self.GOAL_X:
            self.cmd_pub.publish(twist)
            self.get_logger().info('已安全通过斑马线，到达终点停车。', once=True)
            return

        # 3. 分析斑马线冲突区内的行人状态
        pedestrian_in_zone = False
        urgent_stop = False

        for t in self.tracks:
            if not self.is_valid_pedestrian(t):
                continue

            wx, wy = t['pos'][0], t['pos'][1]

            # 过滤掉 Kobuki 自身 (防止雷达把车 B 误判为行人)
            if abs(wx - self.bot_x) < 0.35 and abs(wy) < 0.35:
                continue

            activity = t.get('activity', 'UNKNOWN')
            speed_change = t.get('speed_change', 'UNKNOWN')

            # 判断行人是否处于斑马线冲突区 (1.50m < wx < 2.40m, |wy| < 0.75m)
            if (1.50 < wx < 2.40) and (abs(wy) < 0.75):
                pedestrian_in_zone = True
                if speed_change == 'ACCELERATING' or activity == 'STARTING':
                    urgent_stop = True

        dist_to_stopline = self.STOP_LINE_X - self.bot_x

        # 4. 决策执行
        if urgent_stop:
            # 行人突然加速/起步抢行 -> 紧急制动 (AEB)
            twist.linear.x = 0.0
            self.get_logger().warn('检测到行人加速/起步抢行！紧急制动！', throttle_duration_sec=1.0)

        elif pedestrian_in_zone:
            # 行人在冲突区内 -> 停车线前礼让
            if dist_to_stopline > 0.05:
                twist.linear.x = min(0.15, 0.4 * dist_to_stopline)
            else:
                twist.linear.x = 0.0

        else:
            # 斑马线清空 -> 正常巡航通过 (0.30 m/s)
            twist.linear.x = 0.30

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = KobukiCrosswalkController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()