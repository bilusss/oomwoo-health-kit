# sourced by sweep.sh: the settings of the first round
O="robot_model_type=nav2_amcl::OmniMotionModel"
A() { echo "alpha1=$1 alpha2=$1 alpha3=$1 alpha4=$1 alpha5=$1"; }
SETTINGS=("diff 0.2 (now):" "diff 0.05: $(A 0.05)" "diff 0.02: $(A 0.02)" "omni 0.2: $O" "omni 0.05: $O $(A 0.05)" "omni 0.02: $O $(A 0.02)" "omni 0.01: $O $(A 0.01)"
  "omni 0.02, every 5 cm: $O $(A 0.02) update_min_d=0.05 update_min_a=0.05" "omni 0.02, sigma 0.1: $O $(A 0.02) sigma_hit=0.1" "omni 0.05, sigma 0.1: $O $(A 0.05) sigma_hit=0.1")
