#!/bin/bash
set -e
cd "$(dirname "$0")"
# это фикс вашей библиотеки от нейронки почините пж
F=../src/clover2/clover2_loc/clover2_cam_feature/src/detail/maker_base.cpp
if ! grep -q "lep_mtx" $F; then
  sed -i '1i #include <mutex>\nstatic std::mutex lep_mtx;' $F
  sed -i '/maker_base::get_marker_obj_points(/,/{/ s/{$/{\n    std::lock_guard<std::mutex> lep_lock(lep_mtx);/' $F
  (cd .. && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select clover2_cam_feature)
fi
python3 setup.py
sudo mkdir -p /opt/clover2/map
sudo cp map/simulation.yaml /opt/clover2/map/simulation.yaml
python3 gen_world.py "$@"
