# 公告识别结果（T-0003 识别节点发布）
# 冻结字段见 docs/INTERFACES.md 第 2 节；不得单方面增删改名。

std_msgs/Header header          # frame_id = map
string notice_id                # notice_01 ~ notice_04；未知填 ""
string notice_text              # 纹理对照表里的标题文本；未知填 ""
float32 confidence              # 0.0~1.0
geometry_msgs/PoseStamped pose  # 公告栏中心在世界系的位置与朝向
uint8 status                    # 0=OK  1=LOW_CONF  2=UNKNOWN
