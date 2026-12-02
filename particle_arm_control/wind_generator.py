#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import subprocess
import time
import math

class WindGenerator(Node):
    def __init__(self):
        super().__init__('wind_generator')
        self.get_logger().info('Wind Generator Node has been started.')
        
        # タイマーの設定（例：0.1秒ごとに風向きを更新）
        self.timer = self.create_timer(0.1, self.update_wind)
        self.angle = 0.0

    def update_wind(self):
        # サイン波を使って、風のX成分（左右の風向き）を -1.5 から 1.5 の間で滑らかに変化させる
        # 変化のスピードを調整したい場合は、0.02 を大きくしたり小さくしたりしてください
        wind_x = math.sin(self.angle) * 1.5
        
        # Y成分（前後の風向）や Z成分（落下の強さ）
        wind_y = 0.1
        wind_z = -0.4

        # Gazeboのパーティクルエミッター（rain_emitter）へ風向き設定を送信するコマンド
        cmd = (
            f"gz topic -t /world/rain_world/particle_emitter/rain_emitter/config "
            f"-m gz.msgs.ParticleEmitter "
            f'-p "direction: {{x: {wind_x}, y: {wind_y}, z: {wind_z}}}"'
        )
        
        # コマンドの実行（バックグラウンドで静かに実行）
        subprocess.run(cmd, shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        
        # 角度を進める
        self.angle += 0.02

def main(args=None):
    rclpy.init(args=args)
    node = WindGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
