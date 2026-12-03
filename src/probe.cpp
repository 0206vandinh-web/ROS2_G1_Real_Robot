// Read-only G1 motor / IMU / locomotion service probe. No lowcmd publisher.
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include <string>
using namespace unitree::robot;
using unitree_hg::msg::dds_::LowState_;
int main(int argc,char** argv){
 if(argc!=2){std::cerr<<"Usage: g1_probe NETWORK_INTERFACE\n";return 2;}
 try{
 ChannelFactory::Instance()->Init(0,argv[1]);
 std::atomic<unsigned> count{0};
 ChannelSubscriber<LowState_> sub("rt/lowstate");
 sub.InitChannel([&](const void* msg){
  const auto& s=*static_cast<const LowState_*>(msg);
  unsigned n=++count;
  if(n==1 || n%500==0){
   const auto& imu=s.imu_state();
   std::cout<<"LOWSTATE packets="<<n<<" machine="<<unsigned(s.mode_machine())<<" rpy="<<imu.rpy()[0]<<","<<imu.rpy()[1]<<","<<imu.rpy()[2]<<"\n";
   for(size_t i=0;i<s.motor_state().size();++i){const auto& m=s.motor_state()[i];std::cout<<"motor["<<i<<"] q="<<m.q()<<" dq="<<m.dq()<<" tau="<<m.tau_est()<<" status="<<m.motorstate()<<"\n";} std::cout<<std::flush;
  }
 },1);
 unitree::robot::g1::LocoClient client; client.Init();client.SetTimeout(2.f);
 int id=-1,mode=-1;int r1=client.GetFsmId(id),r2=client.GetFsmMode(mode);
 std::cout<<"FSM query rc="<<r1<<" id="<<id<<" mode_rc="<<r2<<" mode="<<mode<<std::endl;
 std::this_thread::sleep_for(std::chrono::seconds(8));
 std::cout<<"Received "<<count.load()<<" lowstate packets (raw slots, not joint count)\n";
 return count.load()>0 && r1==0 && r2==0?0:1;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
