#!/usr/bin/env bash
# Run the commands from the lessons without a screen and check that they work.
#
# Use it inside the tutorial container, after building the examples:
#   bash ~/scripts/smoke_test.sh              # lessons 1 to 8 and 10 to 13
#   bash ~/scripts/smoke_test.sh nav2-only    # lesson 9 only (slow)
#
# It needs a display. If there is none, it starts Xvfb (a virtual screen).


WS=${WS:-$HOME/ros2_ws}
MODE=${1:-}
PASS=0
FAIL=0
PIDS=()

source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "$WS/install/setup.bash"
set -u
export RCUTILS_COLORIZED_OUTPUT=0
# Use our own domain so we never see other ROS 2 traffic on the network.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
LOG=$(mktemp -d)

if [ -z "${DISPLAY:-}" ]; then
  export DISPLAY=:99
  Xvfb :99 -screen 0 1280x1024x24 >"$LOG/xvfb.log" 2>&1 &
  XVFB=$!
  sleep 2
fi

ok()   { echo "  PASS  $1"; PASS=$((PASS + 1)); }
bad()  { echo "  FAIL  $1"; FAIL=$((FAIL + 1)); }
step() { echo; echo "== $1"; }

# Start a command in the background, in its own process group.
bg() { local name=$1; shift; setsid "$@" >"$LOG/$name.log" 2>&1 & PIDS+=($!); }
stop_all() {
  for pid in "${PIDS[@]:-}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 2
  for pid in "${PIDS[@]:-}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  PIDS=()
  ros2 daemon stop >/dev/null 2>&1 || true
}
trap 'stop_all; [ -n "${XVFB:-}" ] && kill "$XVFB" 2>/dev/null' EXIT

# check "description" "command" "text the output must contain"
check() {
  local out
  out=$(timeout 30 bash -c "$2" 2>&1)
  if grep -qF -- "$3" <<<"$out"; then ok "$1"; else bad "$1"; echo "$out" | tail -8 | sed 's/^/        /'; fi
}
# wait_for "description" "command" "text" seconds
wait_for() {
  local end=$((SECONDS + $4)) out=""
  while [ $SECONDS -lt $end ]; do
    out=$(timeout 15 bash -c "$2" 2>&1)
    if grep -qF -- "$3" <<<"$out"; then ok "$1"; return 0; fi
    sleep 2
  done
  bad "$1"; echo "$out" | tail -8 | sed 's/^/        /'; return 1
}

if [ "$MODE" != "nav2-only" ]; then

step "Lesson 1: nodes, topics, services, actions"
bg turtlesim ros2 run turtlesim turtlesim_node
wait_for "turtlesim node is running" "ros2 node list" "/turtlesim" 20
wait_for "pose topic exists" "ros2 topic list" "/turtle1/pose" 20
check "echo one pose message" "ros2 topic echo /turtle1/pose --once" "linear_velocity"
check "topic type is turtlesim_msgs/msg/Pose" "ros2 topic type /turtle1/pose" "turtlesim_msgs/msg/Pose"
check "publish a velocity command" \
  "ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 2.0}, angular: {z: 1.8}}'" "publishing #1"
check "spawn a second turtle" \
  "ros2 service call /spawn turtlesim_msgs/srv/Spawn \"{x: 2.0, y: 2.0, theta: 0.2, name: 'turtle2'}\"" "name='turtle2'"
check "rotate_absolute action" \
  "ros2 action send_goal /turtle1/rotate_absolute turtlesim_msgs/action/RotateAbsolute '{theta: 1.57}'" "SUCCEEDED"

step "Lesson 2: parameters and launch files"
check "list parameters" "ros2 param list /turtlesim" "background_r"
check "set a parameter" "ros2 param set /turtlesim background_r 150" "Set parameter successful"
check "read it back" "ros2 param get /turtlesim background_r" "150"
check "dump parameters to YAML" "ros2 param dump /turtlesim" "ros__parameters"
stop_all
bg mimic ros2 launch my_first_pkg turtlesim_mimic.launch.py
wait_for "launch file starts three nodes" "ros2 node list" "/mimic" 20
check "YAML parameter file was loaded" "ros2 param get /turtlesim1/sim background_g" "80"
ros2 topic pub -t 4 -r 2 /turtlesim1/turtle1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 2.0}, angular: {z: -1.8}}" >/dev/null 2>&1
check "turtle 2 copies turtle 1 (it left the start point)" \
  "ros2 topic echo /turtlesim2/turtle1/pose --once --field x | head -1 | \
   python3 -c 'import sys; print(\"moved\" if abs(float(sys.stdin.read()) - 5.5444) > 0.2 else \"still\")'" "moved"
stop_all

step "Lesson 3: your own publisher and subscriber"
bg talker ros2 run my_first_pkg talker
bg listener ros2 run my_first_pkg listener
sleep 4
wait_for "talker publishes on /chatter" "ros2 topic echo /chatter --once" "Hello ROS 2" 20
wait_for "listener receives messages" "cat $LOG/listener.log" "I heard" 10
stop_all

step "Lesson 3: create a package the way the lesson does"
NEWWS=$LOG/new_ws
mkdir -p "$NEWWS/src"
(
  cd "$NEWWS/src"
  ros2 pkg create my_talker --build-type ament_python --dependencies rclpy std_msgs --license MIT >/dev/null
  cp "$WS/src/my_first_pkg/my_first_pkg/publisher.py" my_talker/my_talker/talker.py
  sed -i "s|'console_scripts': \[|'console_scripts': [\n            'talker = my_talker.talker:main',|" my_talker/setup.py
  cd "$NEWWS" && colcon build --packages-select my_talker >"$LOG/new_ws_build.log" 2>&1
)
check "new package builds" "tail -1 $LOG/new_ws_build.log" "1 package finished"
bg mytalker bash -c "source $NEWWS/install/setup.bash && ros2 run my_talker talker"
wait_for "new talker publishes" "ros2 topic echo /chatter --once" "Hello ROS 2" 20
stop_all

step "Lesson 4: services and actions"
bg server ros2 run my_first_pkg add_two_ints_server
sleep 2
check "Python client" "ros2 run my_first_pkg add_two_ints_client 2 3" "2 + 3 = 5"
check "CLI service call" \
  "ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts '{a: 10, b: 32}'" "sum=42"
stop_all

step "Lesson 5: TF2"
bg tf ros2 launch my_first_pkg tf_demo.launch.py
sleep 5
check "static transform base_link -> camera_link" \
  "timeout 5 ros2 run tf2_ros tf2_echo base_link camera_link" "Translation: [0.200, 0.000, 0.300]"
check "moving transform base_link -> orbit" \
  "timeout 5 ros2 run tf2_ros tf2_echo base_link orbit" "Translation:"
check "view_frames writes a PDF" "cd $LOG && ros2 run tf2_tools view_frames && ls $LOG" "frames_"
# stop_all stopped the ROS daemon in lesson 4, so the first "ros2 node list"
# here starts a new one that may not have found RViz yet. Retry like lesson 1.
wait_for "RViz started" "ros2 node list" "/rviz" 20
stop_all

step "Lesson 6: URDF"
URDF=$(ros2 pkg prefix --share my_robot)/urdf
check "URDF parses" "check_urdf $URDF/simple_robot.urdf" "Successfully Parsed XML"
bg display ros2 launch my_robot display.launch.py gui:=false
sleep 6
check "robot_state_publisher publishes wheel frames" \
  "timeout 5 ros2 run tf2_ros tf2_echo base_link left_wheel_link" "Translation: [-0.080, 0.170, 0.000]"
stop_all

step "Lesson 7 and 8: Gazebo, sensors, and the ROS bridge"
bg gz ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r -s --headless-rendering empty.sdf"
sleep 8
check "spawn a URDF into Gazebo" \
  "ros2 run ros_gz_sim create -file $URDF/simple_robot.urdf -name simple_bot -z 0.06" "Entity creation successful"
check "Gazebo knows the model" "gz model --list" "simple_bot"
stop_all
bg sim ros2 launch my_robot sim.launch.py headless:=true rviz:=false
wait_for "LiDAR data on /scan" "ros2 topic echo /scan --once --field header.frame_id" "lidar_link" 60
check "clock is bridged" "ros2 topic echo /clock --once" "sec"
check "odometry is bridged" "ros2 topic echo /odom --once --field child_frame_id" "base_link"
ros2 topic pub -t 20 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" >/dev/null 2>&1
check "robot moved forward after /cmd_vel" \
  "ros2 topic echo /odom --once --field pose.pose.position.x | head -1 | \
   python3 -c 'import sys; print(\"moved\" if float(sys.stdin.read()) > 0.1 else \"still\")'" "moved"
check "full TF tree odom -> lidar_link" \
  "timeout 5 ros2 run tf2_ros tf2_echo odom lidar_link" "Translation:"
# Lesson 10, step 4: record a robot run.
setsid ros2 bag record -o "$LOG/robot_run" --topics /scan /odom /tf /tf_static /joint_states /cmd_vel /clock \
  >"$LOG/robot_record.log" 2>&1 &
REC=$!
sleep 6
kill -TERM -- "-$REC"
for _ in $(seq 20); do kill -0 "$REC" 2>/dev/null || break; sleep 0.5; done
check "record a robot run (lesson 10)" "ros2 bag info $LOG/robot_run" "Topic: /scan"
stop_all

fi

if [ "$MODE" = "nav2-only" ]; then
  step "Lesson 9: Nav2 with the TurtleBot 3 simulation, headless"
  bg nav2 ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False
  wait_for "AMCL is active" "ros2 lifecycle get /amcl" "active [3]" 180
  # Same as clicking "2D Pose Estimate" in RViz: the robot starts at (-2.0, -0.5).
  # The rest of Nav2 waits for this pose (its costmaps need map -> base_link), and
  # gives up after 60 seconds, so it has to come early, like in the lesson.
  ros2 topic pub -t 3 -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}" \
    >/dev/null 2>&1
  wait_for "AMCL publishes map -> odom" "timeout 5 ros2 run tf2_ros tf2_echo map odom" "Translation:" 60
  if ! wait_for "Nav2 is active" "ros2 lifecycle get /bt_navigator" "active [3]" 180; then
    echo "        Nav2 errors:"; grep -E "ERROR|Failed" "$LOG/nav2.log" | tail -15 | sed 's/^/        /'
  fi
  check "robot drives to a goal 1 m ahead" \
    "timeout 240 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
     '{pose: {header: {frame_id: map}, pose: {position: {x: -1.0, y: -0.5}, orientation: {w: 1.0}}}}'" \
    "SUCCEEDED"
  stop_all
fi

if [ "$MODE" != "nav2-only" ]; then

step "Lesson 10: rosbag2"
bg turtlesim ros2 run turtlesim turtlesim_node
sleep 3
BAG=$LOG/turtle_bag
setsid ros2 bag record -o "$BAG" --topics /turtle1/cmd_vel /turtle1/pose >"$LOG/record.log" 2>&1 &
REC=$!
sleep 3
ros2 topic pub -t 5 -r 5 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}}" >/dev/null 2>&1
sleep 2
# Stop the recorder (TERM works like Ctrl+C here) and give it time to finish writing the file.
kill -TERM -- "-$REC"
for _ in $(seq 20); do kill -0 "$REC" 2>/dev/null || break; sleep 0.5; done
stop_all
check "bag info shows recorded messages" "ros2 bag info $BAG" "/turtle1/cmd_vel"
check "default storage is MCAP" "ros2 bag info $BAG | grep -i 'storage id'" "mcap"
bg turtlesim ros2 run turtlesim turtlesim_node
sleep 3
bg play ros2 bag play "$BAG" --topics /turtle1/cmd_vel
check "replay drives the turtle" "ros2 topic echo /turtle1/cmd_vel --once" "x: 1.0"
stop_all

step "Lesson 11: debugging tools"
bg talker ros2 run my_first_pkg talker
sleep 3
check "ros2 doctor passes" "ros2 doctor" "checks passed"
check "rqt_tf_tree is installed" "ros2 pkg prefix rqt_tf_tree" "/opt/ros"
check "topic rate" "timeout 5 ros2 topic hz /chatter" "average rate"
bg rqt_graph ros2 run rqt_graph rqt_graph
sleep 5
check "rqt_graph started" "ros2 node list" "rqt_gui"
stop_all

step "Lesson 12: custom interfaces and lifecycle"
check "interface is generated" "ros2 interface show my_interfaces/msg/Num" "int64 num"
bg num ros2 run interfaces_demo num_publisher
sleep 3
check "custom message on /num" "ros2 topic echo /num --once" "num:"
bg add3 ros2 run interfaces_demo add_three_ints_server
sleep 2
check "custom service" \
  "ros2 service call /add_three_ints my_interfaces/srv/AddThreeInts '{a: 1, b: 2, c: 3}'" "sum=6"
stop_all
bg lc ros2 run lifecycle lifecycle_talker
sleep 3
wait_for "lifecycle node starts unconfigured" "ros2 lifecycle get /lc_talker" "unconfigured" 20
check "configure" "ros2 lifecycle set /lc_talker configure" "Transitioning successful"
check "activate" "ros2 lifecycle set /lc_talker activate" "Transitioning successful"
check "now active" "ros2 lifecycle get /lc_talker" "active [3]"
check "active node publishes" "ros2 topic echo /lifecycle_chatter --once" "Lifecycle HelloWorld"
stop_all

step "Lesson 13: namespaces and domains"
bg ts1 ros2 run turtlesim turtlesim_node --ros-args -r __ns:=/robot1
bg ts2 ros2 run turtlesim turtlesim_node --ros-args -r __ns:=/robot2
sleep 4
wait_for "two robots in namespaces" "ros2 topic list" "/robot2/turtle1/pose" 20
stop_all
bg talker7 env ROS_DOMAIN_ID=7 ros2 run demo_nodes_cpp talker
sleep 3
check "same domain sees the talker" "ROS_DOMAIN_ID=7 ros2 topic echo /chatter --once" "Hello World"
check "other domain does not" \
  "ROS_DOMAIN_ID=8 timeout 5 ros2 topic echo /chatter std_msgs/msg/String --once; echo exit=\$?" "exit=124"
stop_all

fi

echo
echo "Result: $PASS passed, $FAIL failed"
[ "$FAIL" -eq 0 ]
