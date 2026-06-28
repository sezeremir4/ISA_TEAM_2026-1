import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/isateam/ISA_TEAM_2026/ros2_ws/install/otonom_arac'
