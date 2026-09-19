std_msgs/Header header

bool dry_run
bool armed
bool connected

# terrain input (from /terrain/validated_state, monitor is the authority)
uint8 raw_terrain
uint8 validated_terrain
uint8 stable_terrain
float32 terrain_confidence
float32 stair_distance_m
float32 stair_score
uint32 stair_edge_count
float32 stair_entry_timer_s
float32 stair_exit_timer_s
string health_state

# FSM and intent
string fsm_state
string desired_primitive
string last_command

# robot state (Genisom HighLevel SDK)
int32 control_source
int32 machine_status
int32 current_motion_status
int32 speed_level
float32 speed_line_mps
float32 speed_translation_mps
float32 speed_angle_radps
string expected_motion_status

# safety gates
bool software_estop_ok
bool hardware_estop_ok
bool robot_state_fresh
bool terrain_state_fresh
bool upstream_cmd_fresh
bool control_ok
bool machine_status_allowed
bool fault_latched

# move arbitration
float32 current_move_scale
# Latest MoveTick arbitration, NOT a robot execution acknowledgement.
bool move_dispatch_requested
float32 move_forward_back
float32 move_left_right
float32 move_yaw
string move_reason
# ROS receipt to latest arbitration, not browser-to-robot execution latency
float64 move_command_age_ms
bool posture_command_in_flight
bool posture_ack_received

string block_reason
string status
string control_event
float64 control_event_age_s
uint32 control_lost_count
