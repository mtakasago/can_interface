#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import can
import struct
import math
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Header

class CanToRos2Node(Node):
    def __init__(self):
        super().__init__('tamagawa_imu_conv')

        # パラメータの宣言
        self.declare_parameter('can_interface', 'can0')
        self.declare_parameter('can_bustype', 'socketcan')
        self.declare_parameter('can_bitrate', 500000)  # 500kbps

        can_interface = self.get_parameter('can_interface').value
        can_bustype = self.get_parameter('can_bustype').value
        can_bitrate = self.get_parameter('can_bitrate').value

        # CANバスの初期化
        try:
            if can_bustype == 'socketcan':
                # socketcanの場合、bitrateは事前にOSレベルで設定
                self.bus = can.interface.Bus(channel=can_interface, bustype=can_bustype)
                self.get_logger().info(f'CAN interface {can_interface} initialized (socketcan mode)')
            else:
                # その他のインターフェース（kvaser, peak等）の場合
                self.bus = can.interface.Bus(
                    channel=can_interface,
                    bustype=can_bustype,
                    bitrate=can_bitrate
                )
                self.get_logger().info(f'CAN interface {can_interface} initialized at {can_bitrate} bps')

        except Exception as e:
            self.get_logger().error(f'Failed to initialize CAN: {e}')
            raise

        # パブリッシャーの作成
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.vel_pub = self.create_publisher(TwistStamped, 'velocity', 10)

        # タイマーでCANメッセージを読み取り（1ms周期）
        self.timer = self.create_timer(0.001, self.read_and_process_can)

        # データ保存用
        self.can_data = {
            'counter': 0,
            'angular_velocity': [0, 0, 0],
            'acceleration': [0, 0, 0],
            'status': 0,
            'input_velocity': 0,
            'angles': [0, 0, 0]
        }

        # 最後に受信したメッセージID
        self.last_received_ids = set()

        self.get_logger().info('CAN to ROS2 node started')

    def read_and_process_can(self):
        """CANメッセージの読み取りと処理"""
        try:
            msg = self.bus.recv(timeout=0.0)
            if msg:
                self.parse_and_convert(msg)

                # 3つのメッセージが揃ったらパブリッシュ
                if len(self.last_received_ids) >= 3:
                    self.publish_ros_messages()
                    self.last_received_ids.clear()

        except Exception as e:
            self.get_logger().error(f'CAN read error: {e}')

    def parse_and_convert(self, msg):
        """CANメッセージのパースと物理値への変換"""
        if msg.arbitration_id == 0x319:
            # カウンタ (U2)
            self.can_data['counter'] = struct.unpack('>H', msg.data[0:2])[0]

            # 角速度 (I2) - 200/2^15 °/s → rad/s
            scale = (200.0 / 32768.0) * (math.pi / 180.0)
            self.can_data['angular_velocity'][0] = struct.unpack('>h', msg.data[2:4])[0] * scale
            self.can_data['angular_velocity'][1] = struct.unpack('>h', msg.data[4:6])[0] * scale
            self.can_data['angular_velocity'][2] = struct.unpack('>h', msg.data[6:8])[0] * scale

            self.last_received_ids.add(0x319)

        elif msg.arbitration_id == 0x31A:
            # ステータス (U2)
            self.can_data['status'] = struct.unpack('>H', msg.data[0:2])[0]

            # 加速度 (I2) - 100/2^15 m/s²
            scale = 100.0 / 32768.0
            self.can_data['acceleration'][0] = struct.unpack('>h', msg.data[2:4])[0] * scale
            self.can_data['acceleration'][1] = struct.unpack('>h', msg.data[4:6])[0] * scale
            self.can_data['acceleration'][2] = struct.unpack('>h', msg.data[6:8])[0] * scale

            self.last_received_ids.add(0x31A)

        elif msg.arbitration_id == 0x31B:
            # 入力速度 (I2) - 0.01 m/s
            self.can_data['input_velocity'] = struct.unpack('>h', msg.data[0:2])[0] * 0.01

            # 角度 (I2) - 180/2^15 ° → rad
            scale = (180.0 / 32768.0) * (math.pi / 180.0)
            self.can_data['angles'][0] = struct.unpack('>h', msg.data[2:4])[0] * scale  # roll
            self.can_data['angles'][1] = struct.unpack('>h', msg.data[4:6])[0] * scale  # pitch
            self.can_data['angles'][2] = struct.unpack('>h', msg.data[6:8])[0] * scale  # yaw

            self.last_received_ids.add(0x31B)

    def publish_ros_messages(self):
        """ROS2メッセージのパブリッシュ"""
        current_time = self.get_clock().now().to_msg()

        # IMUメッセージ
        imu_msg = Imu()
        imu_msg.header.stamp = current_time
        imu_msg.header.frame_id = 'imu_link'

        # 角速度
        imu_msg.angular_velocity.x = self.can_data['angular_velocity'][0]
        imu_msg.angular_velocity.y = self.can_data['angular_velocity'][1]
        imu_msg.angular_velocity.z = self.can_data['angular_velocity'][2]

        # 加速度
        imu_msg.linear_acceleration.x = self.can_data['acceleration'][0]
        imu_msg.linear_acceleration.y = self.can_data['acceleration'][1]
        imu_msg.linear_acceleration.z = self.can_data['acceleration'][2]

        # オリエンテーション（ロール、ピッチ、ヨーから四元数）
        roll = self.can_data['angles'][0]
        pitch = self.can_data['angles'][1]
        yaw = self.can_data['angles'][2]

        # 四元数への変換
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        imu_msg.orientation.w = cr * cp * cy + sr * sp * sy
        imu_msg.orientation.x = sr * cp * cy - cr * sp * sy
        imu_msg.orientation.y = cr * sp * cy + sr * cp * sy
        imu_msg.orientation.z = cr * cp * sy - sr * sp * cy

        self.imu_pub.publish(imu_msg)

        # 速度メッセージ
        vel_msg = TwistStamped()
        vel_msg.header.stamp = current_time
        vel_msg.header.frame_id = 'base_link'
        vel_msg.twist.linear.x = self.can_data['input_velocity']

        self.vel_pub.publish(vel_msg)

        # デバッグ情報
        self.get_logger().debug(
            f"Published - Counter: {self.can_data['counter']}, "
            f"Vel: {self.can_data['input_velocity']:.2f} m/s, "
            f"Status: {self.can_data['status']}"
        )

    def __del__(self):
        """デストラクタ"""
        if hasattr(self, 'bus'):
            self.bus.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = CanToRos2Node()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
