# ROS 2 워크스페이스 환경: source ~/sar_vision/ros2/env.sh
# ROS(시스템 python3.12)가 sar_vision 코드(src.autonomy)와 .venv 패키지를 찾게 한다. .venv도 Python 3.12라 호환.
# .venv는 PYTHONPATH 맨 뒤 → numpy 등은 시스템(ROS가 빌드에 쓴) 것이 먼저 잡힘.
export SAR_VISION_ROOT="$HOME/sar_vision"
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/rescue_tank_ws/install/setup.bash" ] && source "$HOME/rescue_tank_ws/install/setup.bash"
export PYTHONPATH="$SAR_VISION_ROOT:${PYTHONPATH:-}:$SAR_VISION_ROOT/.venv/lib/python3.12/site-packages"
