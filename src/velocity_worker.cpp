// Separate process to avoid linking ROS RMW and SDK bundled DDS into one executable.
// No mode switching. Each command is a short finite-duration high-level request.
#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
int main(int argc,char** argv){
 if(argc!=3 || std::string(argv[2])!="--physical-test"){std::cerr<<"Explicit physical test flag required\n";return 2;}
 try{
 unitree::robot::ChannelFactory::Instance()->Init(0,argv[1]);
 unitree::robot::g1::LocoClient client; client.Init();client.SetTimeout(0.5f);
 int fsm=-1; if(client.GetFsmId(fsm)!=0){std::cerr<<"FSM query failed\n";return 1;}
 std::cout<<"G1_READY "<<fsm<<std::endl;
 std::string line; bool moved=false; int rc=0;
 while(std::getline(std::cin,line)){
  if(line=="QUIT")break;
  std::istringstream is(line); float x,y,w;std::string extra;
  if(!(is>>x>>y>>w)||is>>extra||!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(w)){rc=-1;break;}
  x=std::clamp(x,-0.10f,0.15f);y=0.f;w=std::clamp(w,-0.25f,0.25f);
  moved=true;
  rc=client.SetVelocity(x,y,w,0.30f);
  std::cout<<"G1_RC "<<rc<<std::endl;
  if(rc!=0)break;
 }
 if(moved)client.StopMove();
 return rc==0?0:1;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
