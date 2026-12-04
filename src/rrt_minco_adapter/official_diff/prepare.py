#!/usr/bin/env python3
"""Apply the reviewed comparison-only patch to a freshly extracted pinned source."""
from pathlib import Path
import shutil
import sys

root = Path(sys.argv[1]) / 'src/diff_planner'


def replace(relative, old, new):
    path = root / relative
    text = path.read_text()
    if text.count(old) != 1:
        raise RuntimeError('Unexpected upstream content (extract clean source first): ' + relative)
    path.write_text(text.replace(old, new))


header = 'plan_env/include/plan_env/grid_map.h'
replace(header, '  GridMap() {}', '''  // Only the isolated static comparison worker sets this occupancy adapter.
  std::function<int(const Eigen::Vector3d &)> comparison_occupancy;
  GridMap() {}''')
p = root / header
p.write_text('#include <functional>\n' + p.read_text())
for method in ('getOccupancy', 'getInflateOccupancy'):
    signature = 'inline int GridMap::' + method + '(Eigen::Vector3d pos)\n{'
    replace(header, signature, signature + '\n  if (comparison_occupancy) return comparison_occupancy(pos);')

replace('traj_opt/include/optimizer/poly_traj_optimizer.h', '    int piece_num_;', '''    bool comparison_fixed_height_ = false;
    double comparison_height_ = 0.5;
    int piece_num_;''')
optimizer = 'traj_opt/src/poly_traj_optimizer.cpp'
replace(optimizer, '    Eigen::Map<Eigen::VectorXd> Vt(x_init', '''    if (comparison_fixed_height_)
      for (int i = 0; i < initInnerPts.cols(); ++i) x_init[3*i+2] = comparison_height_;
    Eigen::Map<Eigen::VectorXd> Vt(x_init''')
replace(optimizer, '    opt->jerkOpt_.generate(P, T);', '''    Eigen::MatrixXd planar = P;
    if (opt->comparison_fixed_height_) planar.row(2).setConstant(opt->comparison_height_);
    opt->jerkOpt_.generate(planar, T);''')
replace(optimizer, '    opt->VirtualTGradCost(T, t, gradT, gradt, time_cost);', '''    if (opt->comparison_fixed_height_) gradP.row(2).setZero();
    opt->VirtualTGradCost(T, t, gradT, gradt, time_cost);''')
replace(optimizer, '    nh.param("optimization/constraint_points_perPiece"', '''    nh.param("comparison/fixed_height", comparison_fixed_height_, false);
    nh.param("comparison/height", comparison_height_, 0.5);
    nh.param("optimization/constraint_points_perPiece"''')
p = root / 'plan_manage/CMakeLists.txt'
p.write_text(p.read_text() + '''
# Isolated static-map comparison; never publishes flight commands.
add_executable(diff_static_planner src/diff_static_planner.cpp src/planner_manager.cpp)
target_link_libraries(diff_static_planner ${catkin_LIBRARIES})
''')
shutil.copyfile(Path(__file__).with_name('diff_static_planner.cpp'),
                root / 'plan_manage/src/diff_static_planner.cpp')
