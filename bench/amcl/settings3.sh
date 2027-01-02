# sourced by sweep.sh: third round, for wheels that slip: more doubt about the odometry, and more frequent corrections
O="robot_model_type=nav2_amcl::OmniMotionModel"
A() { echo "alpha1=$1 alpha2=$1 alpha3=$1 alpha4=$1 alpha5=$1"; }
F() { echo "update_min_d=$1 update_min_a=$1"; }
SETTINGS=("now:" "now, every 5 cm: $(F 0.05)" "now, every 2 cm: $(F 0.02)" "0.5, every 5 cm: $(A 0.5) $(F 0.05)" "0.5, every 2 cm: $(A 0.5) $(F 0.02)" "1.0, every 2 cm: $(A 1.0) $(F 0.02)"
  "omni 0.2, every 5 cm: $O $(F 0.05)" "omni 0.2, every 2 cm: $O $(F 0.02)" "omni 0.5, every 2 cm: $O $(A 0.5) $(F 0.02)" "omni 1.0, every 2 cm: $O $(A 1.0) $(F 0.02)"
  "omni 0.5, 2 cm, sigma 0.1: $O $(A 0.5) $(F 0.02) sigma_hit=0.1" "omni 0.2, 2 cm, sigma 0.1: $O $(F 0.02) sigma_hit=0.1")
