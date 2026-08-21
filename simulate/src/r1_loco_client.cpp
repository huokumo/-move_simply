#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/r1/loco/r1_loco_client.hpp>

namespace
{
void PrintUsage(const char* executable)
{
  std::cerr << "Usage:\n"
            << "  " << executable << " <domain_id> <interface> status\n"
            << "  " << executable << " <domain_id> <interface> stand|start|stop|damp\n"
            << "  " << executable << " <domain_id> <interface> move <vx> <vy> <yaw_rate> [duration]\n";
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc < 4) {
    PrintUsage(argv[0]);
    return EXIT_FAILURE;
  }

  try {
    const int domain_id = std::stoi(argv[1]);
    const std::string interface = argv[2];
    const std::string command = argv[3];
    unitree::robot::ChannelFactory::Instance()->Init(domain_id, interface);

    unitree::robot::r1::LocoClient client;
    client.Init();
    client.SetTimeout(5.0f);

    int result = 0;
    if (command == "status") {
      int fsm_id = -1;
      int fsm_mode = -1;
      result = client.GetFsmId(fsm_id);
      if (result == 0) result = client.GetFsmMode(fsm_mode);
      std::cout << "fsm_id=" << fsm_id << " fsm_mode=" << fsm_mode << '\n';
    } else if (command == "stand") {
      result = client.StandUp();
    } else if (command == "start") {
      result = client.Start();
    } else if (command == "stop") {
      result = client.StopMove();
    } else if (command == "damp") {
      result = client.Damp();
    } else if (command == "move" && (argc == 7 || argc == 8)) {
      const float vx = std::stof(argv[4]);
      const float vy = std::stof(argv[5]);
      const float yaw_rate = std::stof(argv[6]);
      const float duration = argc == 8 ? std::stof(argv[7]) : 1.0f;
      result = client.SetVelocity(vx, vy, yaw_rate, duration);
    } else {
      PrintUsage(argv[0]);
      return EXIT_FAILURE;
    }

    if (result != 0) {
      std::cerr << "R1 command failed, code=" << result << '\n';
      return EXIT_FAILURE;
    }
    std::cout << "R1 command accepted: " << command << '\n';
    return EXIT_SUCCESS;
  } catch (const std::exception& error) {
    std::cerr << "Invalid argument or DDS error: " << error.what() << '\n';
    return EXIT_FAILURE;
  }
}
