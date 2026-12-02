import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3Stamped
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np

class ParticleFlowPublisher(Node):
    def __init__(self):
        super().__init__('particle_flow_publisher')
        
        # 1. CvBridgeの初期化（ROSの画像メッセージをOpenCV形式に変換するツール）
        self.bridge = CvBridge()
        
        # 2. Gazeboの仮想カメラトピックをサブスクライブ
        # ※トピック名はGazeboの設定や ros_gz_bridge の設定に合わせて変更してください
        # 例: '/camera/image_raw' や '/world/default/model/robot/link/camera/sensor/camera/image'
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        
        # 3. 粒子解析結果をパブリッシュするトピック
        self.publisher_ = self.create_publisher(Vector3Stamped, 'particle_flow/velocity', 10)
        
        self.prev_gray = None
        self.roi = (0, 0, 1280, 720) # x, y, w, h
        
        self.get_logger().info('Particle Flow Node (Gazebo Input Version) has been started.')

    def image_callback(self, msg):
        try:
            # ROS 2のImageメッセージをOpenCVのBGR画像に変換
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Error: {e}')
            return

        # 1280x720 にリサイズ（Gazeboのカメラ解像度が最初から1280x720なら不要です）
        frame = cv2.resize(frame, (1280, 720))
        current_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # 最初のフレームの場合は初期化してスキップ
        if self.prev_gray is None:
            self.prev_gray = current_gray
            return

        x_s, y_s, w, h = self.roi
        
        # ROIの切り出しと縮小処理
        small_prev = cv2.resize(self.prev_gray[y_s:y_s+h, x_s:x_s+w], (w//2, h//2))
        small_curr = cv2.resize(current_gray[y_s:y_s+h, x_s:x_s+w], (w//2, h//2))

        # オプティカルフロー計算
        flow = cv2.calcOpticalFlowFarneback(small_prev, small_curr, None, 0.5, 2, 11, 2, 5, 1.1, 0)
        dx = flow[..., 0] * 2.0
        dy = flow[..., 1] * 2.0

        # 閾値処理と平均値計算
        magnitude = np.sqrt(dx**2 + dy**2)
        mask = magnitude > 1.0
        
        if np.any(mask):
            mean_vx = np.mean(dx[mask])
            mean_vy = np.mean(dy[mask])
            mean_speed = np.sqrt(mean_vx**2 + mean_vy**2)
        else:
            mean_vx, mean_vy, mean_speed = 0.0, 0.0, 0.0

        # ROS 2 メッセージの作成とパブリッシュ
        out_msg = Vector3Stamped()
        out_msg.header.stamp = self.get_clock().now().to_msg()
        out_msg.header.frame_id = 'camera_roi_frame'

        out_msg.vector.x = float(mean_vx)
        out_msg.vector.y = float(mean_vy)
        out_msg.vector.z = float(mean_speed)

        self.publisher_.publish(out_msg)
        self.get_logger().info(f'Gazebo Input - Published: Vx={mean_vx:.2f}, Vy={mean_vy:.2f}, Speed={mean_speed:.2f}')

        # 次のループのためにフレームを保存
        self.prev_gray = current_gray

def main(args=None):
    rclpy.init(args=args)
    node = ParticleFlowPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
