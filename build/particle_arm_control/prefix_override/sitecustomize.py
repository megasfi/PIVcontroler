import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/rsakai/ros2_ws/src/particle_arm_control/install/particle_arm_control'
