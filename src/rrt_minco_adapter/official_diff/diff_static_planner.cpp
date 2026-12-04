#include <plan_manage/planner_manager.h>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <fstream>
#include <iomanip>
#include <chrono>

// One request per process, no FSM, controller or command publisher.
int main(int argc, char **argv) {
  ros::init(argc, argv, "diff_static_planner");
  ros::NodeHandle nh("~");
  try {
    std::string input, output;
    if (!nh.getParam("input", input) || !nh.getParam("output", output)) return 2;
    boost::property_tree::ptree data;
    boost::property_tree::read_json(input, data);
    auto array = [](const boost::property_tree::ptree &p) {
      std::vector<double> v; for (auto &item : p) v.push_back(item.second.get_value<double>()); return v;
    };
    auto bounds = array(data.get_child("bounds"));
    auto start = array(data.get_child("start")), goal = array(data.get_child("goal"));
    std::vector<std::vector<double>> boxes;
    for (auto &item : data.get_child("boxes")) boxes.push_back(array(item.second));
    double z, margin, boundary;
    nh.param("comparison/height", z, .5);
    nh.param("margin", margin, .3);
    nh.param("boundary", boundary, 0.);
    if (bounds.size()!=4 || start.size()!=2 || goal.size()!=2) return 2;
    for (auto &box : boxes) if (box.size()!=4) return 2;
    diff_planner::PlanningVisualization::Ptr vis(new diff_planner::PlanningVisualization(nh));
    diff_planner::DiffPlannerManager manager;
    manager.initPlanModules(nh, vis);
    manager.grid_map_->comparison_occupancy = [=](const Eigen::Vector3d &p) {
      if (!p.allFinite() || std::abs(p.z()-z)>1e-5 ||
          p.x()<bounds[0]+boundary || p.x()>bounds[1]-boundary ||
          p.y()<bounds[2]+boundary || p.y()>bounds[3]-boundary) return 1;
      for (const auto &b : boxes)
        if (std::abs(p.x()-b[0])<=b[2]/2+margin && std::abs(p.y()-b[1])<=b[3]/2+margin) return 1;
      return 0;
    };
    auto began = std::chrono::steady_clock::now();
    bool ok = manager.reboundReplan(Eigen::Vector3d(start[0],start[1],z), Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(), Eigen::Vector3d(goal[0],goal[1],z), Eigen::Vector3d::Zero(), true,false,true);
    if (!ok) { ROS_ERROR("Diff native optimization failed"); return 3; }
    auto &traj = manager.traj_.local_traj.traj;
    std::ofstream out(output); out << std::setprecision(17);
    out << "{\"order\":5,\"native_wall_s\":" << std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count() << ",\"duration\":[";
    for (int i=0;i<traj.getPieceNum();++i) { if(i)out<<','; out<<traj[i].getDuration(); }
    out << ']';
    for(int axis=0;axis<3;++axis) {
      out << ",\"coef_" << "xyz"[axis] << "\":[";
      for(int i=0;i<traj.getPieceNum();++i) for(int k=0;k<6;++k) {
        if(i||k) out<<',';
        out<<traj[i].getCoeffMat()(axis,k);
      }
      out<<']';
    }
    out<<'}'; return out.good()?0:4;
  } catch (const std::exception &e) { ROS_ERROR("%s",e.what()); return 2; }
}
