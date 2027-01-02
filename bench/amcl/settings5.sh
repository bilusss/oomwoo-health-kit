# sourced by sweep.sh: fifth round, with the scan odometry: which motion model and how much noise
O="robot_model_type=nav2_amcl::OmniMotionModel"
A() { echo "alpha1=$1 alpha2=$1 alpha3=$1 alpha4=$1 alpha5=$1"; }
SETTINGS=("now:" "0.1: $(A 0.1)" "0.05: $(A 0.05)" "omni 0.2: $O" "omni 0.1: $O $(A 0.1)" "omni 0.05: $O $(A 0.05)" "omni 0.02: $O $(A 0.02)" "omni 0.01: $O $(A 0.01)")
