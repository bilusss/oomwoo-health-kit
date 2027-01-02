# sourced by sweep.sh: fourth round, the odometry gets better instead: a few settings for each kind
O="robot_model_type=nav2_amcl::OmniMotionModel"
A() { echo "alpha1=$1 alpha2=$1 alpha3=$1 alpha4=$1 alpha5=$1"; }
F() { echo "update_min_d=$1 update_min_a=$1"; }
SETTINGS=("now:" "0.5, every 5 cm: $(A 0.5) $(F 0.05)" "0.05: $(A 0.05)" "0.05, every 5 cm: $(A 0.05) $(F 0.05)" "omni 0.2: $O" "omni 0.05: $O $(A 0.05)" "omni 0.05, every 5 cm: $O $(A 0.05) $(F 0.05)"
  "way 0.5, turn 0.02, 5 cm: alpha1=0.02 alpha2=0.02 alpha3=0.5 alpha4=0.02 $(F 0.05)" "way 1.0, turn 0.02, 2 cm: alpha1=0.02 alpha2=0.02 alpha3=1.0 alpha4=0.02 $(F 0.02)")
