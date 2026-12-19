# 巡检状态广播（T-0007，字段冻结见 docs/INTERFACES.md §8）
std_msgs/Header header          # frame_id 留空
uint8 state                     # 0=IDLE 1=RUNNING 2=PAUSED 3=DONE 4=FAULT 5=MANUAL
string mode                     # idle / auto / manual
float32 speed_limit_mps         # 当前限速
float32 progress                # 0.0~1.0，仅 auto 有效，其余为 0
uint8 recognized                # 已识别公告数
uint8 total                     # 公告总数（默认 4）
bool estop                      # 急停是否生效
string detail                   # 故障/拒绝说明，正常为空
