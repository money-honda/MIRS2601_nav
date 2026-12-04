from pathlib import Path
import subprocess,shlex
base=Path.cwd(); build=base/'build/sllidar_ros2'
s=(base/'src/sllidar_ros2/src/sllidar_node.cpp').read_text()
s='#include <fstream>\n#include <thread>\n'+s
s=s.replace('drv->setMotorSpeed();', 'drv->stop(); drv->setMotorSpeed(); std::this_thread::sleep_for(std::chrono::seconds(3));')
s=s.replace('op_result = drv->ascendScanData(nodes, count);','''static std::ofstream raw("logs/lidar-pair-raw.csv");
                for(size_t k=0;k<count;k++) raw<<start_scan_time.nanoseconds()<<","<<getAngle(nodes[k])<<","<<nodes[k].dist_mm_q2<<"\\n";
                raw.flush();
                op_result = drv->ascendScanData(nodes, count);''')
s=s.replace('pub->publish(*scan_msg);','''static std::ofstream pairs("logs/lidar-pair-publish.csv");
        for(size_t k=0;k<node_count;k++) {size_t idx=reverse_data?node_count-1-k:k; pairs<<start.nanoseconds()<<","<<idx<<","<<nodes[k].dist_mm_q2<<","<<scan_msg->ranges[idx]<<","<<(scan_msg->angle_min+idx*scan_msg->angle_increment)<<"\\n";}
        pairs.flush();
        pub->publish(*scan_msg);''')
(base/'tools/lidar_pair.cpp').write_text(s)
flags={}
for line in (build/'CMakeFiles/sllidar_node.dir/flags.make').read_text().splitlines():
 if ' = ' in line:
  a,b=line.split(' = ',1);flags[a]=b
subprocess.run(['c++']+shlex.split(flags['CXX_DEFINES']+' '+flags['CXX_INCLUDES']+' '+flags['CXX_FLAGS'])+['-c',str(base/'tools/lidar_pair.cpp'),'-o',str(base/'tools/lidar_pair.o')],check=True)
a=shlex.split((build/'CMakeFiles/sllidar_node.dir/link.txt').read_text());a[1]=str(base/'tools/lidar_pair.o');a[a.index('-o')+1]=str(base/'tools/lidar_pair');subprocess.run(a,cwd=build,check=True)
