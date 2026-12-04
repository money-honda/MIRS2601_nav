#include "sl_lidar.h"
#include "sl_lidar_driver.h"
#include <iostream>
#include <fstream>
#include <chrono>
#include <cmath>
#include <thread>
using namespace sl;
int main(int argc,char**argv){auto d=*createLidarDriver(); auto c=*createSerialPortChannel(argv[1],256000); if(!SL_IS_OK(d->connect(c)))return 2; std::vector<LidarScanMode> modes; auto r=d->getAllSupportedScanModes(modes); std::cout<<"query "<<r<<std::endl; for(auto m:modes)std::cout<<"MODE "<<m.id<<" "<<m.scan_mode<<" "<<m.us_per_sample<<" "<<m.max_distance<<std::endl; d->stop(); d->setMotorSpeed(); std::this_thread::sleep_for(std::chrono::seconds(3)); LidarScanMode used; r=d->startScanExpress(false,0,0,&used); std::cout<<"START "<<r<<" "<<used.scan_mode<<std::endl; std::ofstream f("logs/lidar-raw-20261007.csv"); f<<"scan,angle_deg,dist_mm_q2,quality\n"; auto end=std::chrono::steady_clock::now()+std::chrono::seconds(12); int n=0; while(SL_IS_OK(r)&&std::chrono::steady_clock::now()<end){sl_lidar_response_measurement_node_hq_t nodes[8192]; size_t count=8192; if(SL_IS_OK(d->grabScanDataHq(nodes,count,1000))){ for(size_t i=0;i<count;i++){double a=nodes[i].angle_z_q14*90.0/16384; if(nodes[i].dist_mm_q2 && (a<1||a>359))f<<n<<","<<a<<","<<nodes[i].dist_mm_q2<<","<<int(nodes[i].quality)<<"\n";}n++;}} d->stop();d->setMotorSpeed(0);d->disconnect();delete d;delete c;std::cout<<"SCANS "<<n<<std::endl;}
