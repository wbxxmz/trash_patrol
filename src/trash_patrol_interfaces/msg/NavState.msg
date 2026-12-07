# 导航状态快照，IF-06 话题与 IF-05 服务共用字段
uint8 state          # 0=IDLE 1=NAVIGATING 2=ARRIVED 3=BLOCKED 4=RECOVERING 5=FAILED
string task_id
string goal_desc
float32 remaining_m
# 契约写 uint8，但 E1001 无法放入 uint8，暂用 uint16，待契约会签
uint16 error_code
geometry_msgs/PoseStamped pose
builtin_interfaces/Time stamp
