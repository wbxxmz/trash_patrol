# IF-09 机械臂 -> 导航
string task_id
bool ready
uint8 reason  # 0=正常 1=未回零 2=夹爪故障 3=超出工作空间
builtin_interfaces/Time stamp
