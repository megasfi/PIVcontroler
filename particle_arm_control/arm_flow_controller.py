import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3Stamped
# 【変更】前回のコントローラー仕様（JointGroupPositionController）に合わせて変更
from std_msgs.msg import Float64MultiArray 

class ArmFlowController(Node):
    def __init__(self):
        super().__init__('arm_flow_controller')

        # 1. 粒子解析トピックのサブスクライバー
        self.subscription = self.create_subscription(
            Vector3Stamped,
            '/particle_flow/velocity', # 先頭にスラッシュを入れてグローバルトピック化
            self.flow_callback,
            10
        )

        # 2. Gazeboコントローラへのパブリッシャー
        # 【変更】前回のros2_controllers.yamlで定義したトピック名と型に完全一致させます
        self.commands_pub = self.create_publisher(
            Float64MultiArray,
            '/arm_position_controller/commands',
            10
        )

        self.current_target_j1 = 0.0

        self.get_logger().info('Arm Flow Controller Node (Position Array Version) has been started.')

    def flow_callback(self, msg):
        # 粒子解析ノードからデータを受信
        vx = msg.vector.x
        vy = msg.vector.y
        speed = msg.vector.z  # 全体の流速（必要に応じてロジックに使用してください）

        # 3. Gazeboに送るメッセージ（Float64MultiArray）の作成
        cmd_msg = Float64MultiArray()

        # ==========================================================
        # 【制御ロジック】ベクトルの値からアームの目標関節角度を計算
        # ==========================================================
        # X方向の動き(vx)に応じて、旋回関節(joint1)の角度を計算
        raw_target_j1 = float(vx * 0.5)

        # Y方向の動き(vy)に応じて、起伏関節(joint2)の角度を計算
        raw_target_j2 = float(vy * 0.5)

        if abs(vx) < 5.0:
            raw_target_j1 = self.current_target_j1

        alpha = 0.2
        target_joint1 = (alpha * raw_target_j1) + ((1.0 - alpha) * self.current_target_j1)

        target_joint2 = raw_target_j2

        self.current_target_j1 = target_joint1

        # 関節の可動範囲（リミット -1.57 〜 +1.57 rad）を考慮してクリッピング
        target_joint1 = max(min(target_joint1, 1.57), -1.57)
        target_joint2 = max(min(target_joint2, 1.57), -1.57)
        
        # YAML側で joints に指定した順番 ['joint1', 'joint2'] で目標角度を配列に入れます
        cmd_msg.data = [target_joint1, target_joint2]

        # パブリッシュ（Gazebo上のアームへ送信）
        self.commands_pub.publish(cmd_msg)
        self.get_logger().info(f'Sent Command to Gazebo -> Joint1: {target_joint1:.2f}, Joint2: {target_joint2:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = ArmFlowController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
