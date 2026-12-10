// Gazebo Classic 11 visual-only mirror: all models are static; no robot control.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <ignition/math/Pose3.hh>
#include <fstream>
#include <string>
#include <cmath>
#include <functional>
#include <chrono>
namespace gazebo {
class G1Mirror : public WorldPlugin {
  physics::WorldPtr world; event::ConnectionPtr conn; std::string path; std::chrono::steady_clock::time_point last{};
 public:
  void Load(physics::WorldPtr w,sdf::ElementPtr s) override {
    world=w; path=s->Get<std::string>("pose_file");
    conn=event::Events::ConnectWorldUpdateBegin(std::bind(&G1Mirror::Update,this));
  }
  void Update(){
    auto now=std::chrono::steady_clock::now();
    if(now-last<std::chrono::milliseconds(40)) return; last=now;
    std::ifstream f(path); std::string n; double x,y,z,qx,qy,qz,qw;
    while(f>>n>>x>>y>>z>>qx>>qy>>qz>>qw){
      if(n.rfind("twin_",0)!=0) continue;
      if(!std::isfinite(x+y+z+qx+qy+qz+qw)) continue;
      auto m=world->ModelByName(n); if(m) m->SetWorldPose(ignition::math::Pose3d(ignition::math::Vector3d(x,y,z),ignition::math::Quaterniond(qw,qx,qy,qz)));
    }
  }
}; GZ_REGISTER_WORLD_PLUGIN(G1Mirror)
}
