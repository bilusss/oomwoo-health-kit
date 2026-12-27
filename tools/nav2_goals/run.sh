#!/usr/bin/env bash
# The README's drive-to-goal flow with N random reachable goals, inside makerspet/oomwoo:jazzy-dev (stock packages):
#   docker run --rm --shm-size=2g -v $KIT:/kit:ro -v $KIT/tools/nav2_goals:/goals:ro -v $OUTDIR:/out IMAGE \
#     bash /goals/run.sh /out SEED N [sed expressions applied to oomwoo_one/config/navigation.yaml]
OUT=$1 SEED=$2 N=$3; shift 3
source /opt/ros/jazzy/setup.bash; source /ros_ws/install/setup.bash
mkdir -p $OUT
CFG=$(readlink -f /ros_ws/install/oomwoo_one/share/oomwoo_one/config/navigation.yaml)
cp $CFG /tmp/stock.yaml
for e in "$@"; do sed -i -E "$e" $CFG; done
diff /tmp/stock.yaml $CFG > $OUT/config.diff
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=66
export FASTRTPS_DEFAULT_PROFILES_FILE=/kit/tools/fastdds_service_wait.xml
ros2 launch oomwoo_gazebo world.launch.py headless:=true > $OUT/world.log 2>&1 &
ros2 launch oomwoo_clean nav.launch.py use_sim_time:=true coverage:=true > $OUT/nav.log 2>&1 &
python3 /goals/drive.py --seed $SEED --n $N --out $OUT/goals.json > $OUT/drive.out 2>&1
echo "rc=$?" >> $OUT/drive.out
grep -c "collision ahead" $OUT/nav.log > $OUT/collision_ahead.count
