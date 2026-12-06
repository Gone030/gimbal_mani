# 같은 실행의 회전과 사전 접근을 묶는다.
uint8 ROTATE=1
uint8 PRE_GRASP=2
uint8 CANCEL=3
uint8 HOME=4
uint8 OPEN_GRIPPER=5
uint8 FINAL_WAYPOINT=6
uint8 FINAL_READY=7
uint8 CLOSE_GRIPPER=8
# 시뮬레이션이 최종 접근을 확인한 뒤 실기체로 보내는 여섯 축의 도착 자세다.
uint8 FINAL_TARGET=9

std_msgs/Header header
uint64 run_id
uint8 stage
string[] joint_names
float64[] joint_positions
