#!/bin/bash
# Headless Radar4VoxMap demo: roscore + radar_4_vox_map_ros node + synthetic radar sequence.
# Usage: /docker/run_demo.sh [3d|2d] [n_frames]
MODE=${1:-3d}; NF=${2:-300}
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11407}
PORT=${ROS_MASTER_URI##*:}
roscore -p "$PORT" >/tmp/roscore.log 2>&1 &
for i in $(seq 1 50); do rostopic list >/dev/null 2>&1 && break; sleep 0.2; done
roslaunch radar_4_vox_map radar_4_vox_map_ros.launch radar_dataset_type:=vod radar_4_vox_map_type:=$MODE \
    publish_ground_truth_pose:=false input_radar_topic:=/radar/points >/tmp/node.log 2>&1 &
LPID=$!
echo "[demo] Radar4VoxMap ($MODE) on a synthetic 4D-radar sequence ($NF frames)"
python3 /docker/synthetic_radar_eval.py "$NF"
RC=$?
grep -m3 "CORE executed" /tmp/node.log | sed 's/^/[node] /'
echo "[node] mean core time: $(grep 'CORE executed' /tmp/node.log | awk '{s+=$(NF-1);n++} END{if(n) printf "%.2f ms over %d frames", s/n, n}')"
grep -E "ERROR|FATAL|terminate|Segmentation" /tmp/node.log | head -5
kill $LPID 2>/dev/null; sleep 1; pkill -f roscore; pkill -f rosmaster
exit $RC
