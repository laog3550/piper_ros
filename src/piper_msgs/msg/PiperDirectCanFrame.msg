std_msgs/Header header
uint32 can_id
uint8[8] raw_data
uint8 joint_index
float64[2] joint_position_rad
float64 gripper_position_m
# 夹爪力矩，单位 N·m。0x159 为下发指令参数（非负），0x2A8 为实测反馈（保留符号）。
# 两种力矩语义不同，训练须明确声明标签来源，不得混用；时间戳来自 header.stamp。
float64 gripper_effort_nm
uint8 gripper_status
uint8 gripper_set_zero
