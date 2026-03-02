#pragma once
#include <thread>
#include <chrono>
#include <regex>

#include <string.h>
#include <vector>

#include <cstdio>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <array>

namespace SystemCommand {

  static int32_t systemExecute(const char *cmd, std::vector<std::string> &resvec) {
    resvec.clear();
    FILE *pp = popen(cmd, "r");
    if (!pp) {
      std::cout << "error: " << "\n";
      return -1;
    }
    char tmp[4024];
    while (fgets(tmp, sizeof(tmp), pp) != NULL) {
      std::cout << "tmp: " << tmp << "\n";
      if (tmp[strlen(tmp) - 1] == '\n') {
        tmp[strlen(tmp) - 1] = '\0';
      }
      resvec.push_back(tmp);
    }
    pclose(pp);
    return resvec.size();
  }

  static bool isNetworkConnected(const char *addr) {
    std::string ping_cmd = "ping -c 2 " + std::string(addr) +
                           " | awk -F\"[% ]\" \'/packet loss/{print $8}\' ";
    std::vector<std::string> output(0);
    int res = systemExecute(ping_cmd.c_str(), output);
    if (!res) {
      return false;
    }

    int loss = atoi(output[0].c_str());
    return (loss != 100);
  }

  static std::string exec(const char *cmd) {
    std::array<char, 128> buffer;
    std::string result;
    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd, "r"), pclose);
    if (!pipe) {
      throw std::runtime_error("popen() failed!");
    }
    while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
      result += buffer.data();
    }
    return result;
  }

  static bool CheckConnection(std::string addr) {
    std::string cmd = "ping -c 2 " + addr;
    std::string output_str = exec(cmd.c_str());
    std::smatch match_result;
    std::regex reg("([0-9]*)% packet loss");
    bool search_result = std::regex_search(output_str, match_result, reg);
    std::cout << "result:\n " << output_str << std::endl;

    bool final_ret = false;
    if (search_result) {
      std::cout << "match!\n";
      //for (int i = 0; i < match_result.size(); ++i) {
      //  std::cout << i  << " : " << match_result[i] << " \n";
      //}
      auto loss = match_result[1].str();
      auto loss_int = stoi(loss);
      //std::cout << "num str:" << loss << std::endl;
      //std::cout << "num int:" << stoi(loss) << std::endl;
      if (loss_int == 0) {
        final_ret = true;
      }
    } else {
      std::cout << "not match!\n";
    }

    return final_ret;
  }

  static bool StopNTP(std::string addr) {
    std::cout << "====> StopNTP\n";
    std::string cmd_stop_ntp = "echo 'andylei' | sudo -S service ntp stop";
    exec(cmd_stop_ntp.c_str());
  }

  static bool StartNTP(std::string addr) {
    std::cout << "====> SartNTP\n";
    std::string cmd_stop_ntp = "echo 'andylei' | sudo -S service ntp start";
    exec(cmd_stop_ntp.c_str());
  }

  static bool NTPdate(std::string addr) {
    std::string cmd = "echo 'andylei' | sudo -S ntpdate " + addr;
    /*
    $ sudo ntpdate 0.ubuntu.pool.ntp.org
    29 Oct 17:52:22 ntpdate[13123]: adjust time server 139.199.214.202 offset -0.024833 sec

    $ sudo ntpdate 192.168.8.11
    29 Oct 17:53:30 ntpdate[13272]: no server suitable for synchronization found
    */
    std::string output_str = exec(cmd.c_str());
    std::smatch match_result;
    std::regex reg("adjust time server ([0-9.]*) offset ([0-9.-]*) sec");
    bool search_result = std::regex_search(output_str, match_result, reg);
    std::cout << "result:\n " << output_str << std::endl;

    bool final_ret = false;
    if (search_result) {
      std::cout << "match!\n";
      //for (int i = 0; i < match_result.size(); ++i) {
      //  std::cout << i  << " : " << match_result[i] << " \n";
      //}

      auto ip = match_result[1].str();
      auto offset = stof(match_result[2].str());
      std::cout << "ip:" << ip << std::endl;
      std::cout << "offset:" << offset << std::endl;

      final_ret = true;
    } else {
      std::cout << "not match!\n";
    }

    return final_ret;
  }

  class TimeSync{
  public:
    TimeSync(std::string _addr){
      addr = _addr;
    }

    void SyncTime() {
      while (!CheckConnection(addr)) {
        std::cout << "====> disconnected\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      std::cout << "====> connected\n";

      StopNTP(addr);
      while (!NTPdate(addr)) {
        std::cout << "====> NTPdate failed" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      std::cout << "====> NTPdate succ" << std::endl;
      StartNTP(addr);
    }

  private:
    std::string addr;
  };
}
