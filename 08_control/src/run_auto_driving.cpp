// Native entry point. Keep ROS environment setup local to the process.
// Arguments are positional parameters, never interpolated into shell code.
#include <filesystem>
#include <iostream>
#include <string>
#include <unistd.h>

int main(int argc,char** argv) {
  const char* usage="Usage: ./run_auto_driving --target_dis_m METRES [--inspect]\n"
    "       ./run_auto_driving --map   (viewer only, no vehicle access)\n"
    "1.0 to 5.5 m along initial +x. Drives the powered car unless --inspect is specified.\n";
  if(argc==2 && std::string(argv[1])=="--help") { std::cout<<usage; return 0; }
  const bool map_only=argc==2 && std::string(argv[1])=="--map";
  if(!map_only && ((argc!=3 && argc!=4) || std::string(argv[1])!="--target_dis_m" ||
     (argc==4 && std::string(argv[3])!="--inspect"))) {
    std::cerr<<usage; return 1;
  }
  auto dir=std::filesystem::canonical("/proc/self/exe").parent_path();
  if(chdir(dir.c_str()))return 1;
  if(map_only) {
    execl("/usr/bin/python3","python3","-I","install/share/pathsentry/live/map_server.py","--ensure",nullptr);
    return 1;
  }
  execl("/bin/bash","bash","-ec",
      "timeout 4s /usr/bin/python3 -I install/share/pathsentry/live/map_server.py --ensure || "
      "echo 'Map server unavailable' >&2\n"
      "source /opt/ros/humble/setup.bash\n"
      "source install/share/pathsentry/local_setup.bash\n"
      "export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1\n"
      "exec ./install/lib/pathsentry/auto_node \"$@\"",
      "run_auto_driving",argc==4?"--inspect":"--drive",argv[2],nullptr);
  std::cerr<<"Cannot load X5 runtime\n";
  return 1;
}
