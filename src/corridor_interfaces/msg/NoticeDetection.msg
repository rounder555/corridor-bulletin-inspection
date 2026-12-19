# 公告栏候选检测结果（T-0002 感知节点发布）
# 冻结字段见 docs/INTERFACES.md 第 2 节；不得单方面增删改名。

std_msgs/Header header          # stamp = 触发帧时间（仿真时钟），frame_id = camera_color_optical_frame
string detection_id             # 帧内唯一，如 "f00123_d0"
uint8 candidate_type            # 1=公告栏  2=指示标识
float32[4] bbox_norm            # x_min, y_min, x_max, y_max，图像归一化 0~1
float32 depth_m                 # 深度相机中心距，无效填 -1.0
float32 range_m                 # 雷达测距，无效填 -1.0
float32 confidence              # 0.0~1.0
