/* 运行配置：改成 rosbridge 即可切换真实 ROS 2 数据 */
window.APP_CONFIG = {
  dataSource: 'rosbridge',               // 'mock' | 'rosbridge'

  rosbridge: {
    url: 'ws://127.0.0.1:9091',
    reconnectMs: 4000
  },

  topics: {
    odom: '/odom',                       // nav_msgs/Odometry
    scan: '/scan',                       // sensor_msgs/LaserScan
    camera: '/camera/color/image_raw',   // sensor_msgs/Image (rgb8/bgr8)
    result: '/recognition/notice_results',// corridor_interfaces/msg/NoticeResult
    inspection: '/inspection/state',     // corridor_interfaces/msg/InspectionState (T-0007)
    cmdVel: '/control/cmd_vel',          // geometry_msgs/Twist (手动速度请求)
    heartbeat: '/control/heartbeat',     // std_msgs/Empty (手动模式 1 Hz 心跳)
    /* T-0008 / D-038：SLAM 静态图 + Nav2 点位导航 */
    goalPose: '/goal_pose',              // geometry_msgs/PoseStamped (map) 点图设点 → 导航桥
    goals: '/nav/goals',                 // nav_msgs/Path 目标队列回显
    navStatus: '/nav/status',            // std_msgs/String (JSON) 导航状态
    plan: '/plan'                        // nav_msgs/Path Nav2 规划路径
  },

  nav: {
    clearService: '/nav/clear_goals',
    clearType: 'std_srvs/Empty',
    maxGoals: 20
  },


  control: {
    commandService: '/inspection/command',
    commandType: 'corridor_interfaces/srv/InspectionCommand',
    estopService: '/inspection/estop',
    estopType: 'corridor_interfaces/srv/EmergencyStop',
    stateType: 'corridor_interfaces/msg/InspectionState',
    defaultSpeed: 0.20,
    minSpeed: 0.10,
    maxSpeed: 0.50
  },

  thresholds: {
    minSafeDistance: 0.30,
    lowConfidence: 0.60,
    logRateHz: 10
  }
};
