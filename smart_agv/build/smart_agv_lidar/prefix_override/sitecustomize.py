import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/jetson_orin/agv_wifi_update/smart_agv/install/smart_agv_lidar'
