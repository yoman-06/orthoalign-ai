from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data

SENSOR_QOS = qos_profile_sensor_data  # images: best effort, volatile
RELIABLE_QOS = QoSProfile(            # commands / results
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
