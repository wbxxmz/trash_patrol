# IF-10 机械臂 -> 编排/导航
string task_id
uint8 result          # 0=OK 1=FAIL
uint8 failure_reason  # 0=无 1=抓空 2=滑落 3=超时 4=碰撞保护 5=目标不在视野
uint8 retry_index     # 0=首次 1=重抓（最多 1 次）
builtin_interfaces/Time stamp
