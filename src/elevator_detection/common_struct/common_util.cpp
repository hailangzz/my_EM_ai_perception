#include "common_util.hpp"

unsigned long long GetMicroSecond()
{
  timespec time;
  clock_gettime(CLOCK_MONOTONIC, &time);
  return (time.tv_sec * 1000 + (time.tv_nsec / (1000 * 1000)));
}

void MakeDir(std::string &path)
{
  struct timeval now_time;
  gettimeofday(&now_time, NULL);
  time_t tt = now_time.tv_sec;
  tm *temp = localtime(&tt);
  char time_str[256] = {0};
  sprintf(time_str, "%s/Image_%04d_%02d_%02d_%02d_%02d_%02d", path.c_str(), temp->tm_year + 1900, temp->tm_mon + 1, temp->tm_mday, temp->tm_hour, temp->tm_min, temp->tm_sec);
  auto oldmask = umask(0);
  path = time_str;
  mkdir(path.c_str(), 0777);
  umask(oldmask);
  path += "/";
  std::cout << "Detect Save Image Path:" << path << std::endl;
}

void DelCheckDir(std::string &directory_path)
{
  namespace fs = boost::filesystem;
  auto now = std::chrono::system_clock::now();
  std::time_t now_time = std::chrono::system_clock::to_time_t(now);
  std::tm *now_tm = std::localtime(&now_time);
  std::string DelFoldName;
  int current_num = int(now_tm->tm_year + 1900) * 360 + int(now_tm->tm_mon + 1) * 30 + int(now_tm->tm_mday);
  for (const auto &entry : fs::directory_iterator(directory_path))
  {
    if (fs::is_directory(entry.status()))
    {
      std::string folder_name = entry.path().filename().string();
      if (folder_name.substr(0, 5) == "Image")
      {
        int used_num = std::stoi(folder_name.substr(6, 4)) * 360 + std::stoi(folder_name.substr(11, 2)) * 30 + std::stoi(folder_name.substr(14, 2));
        int days_difference = current_num - used_num;
        if (std::abs(days_difference) >= 15)
        {
          char command[100] = "rm -r ";
          DelFoldName = directory_path + "/" + folder_name;
          std::cout << "Fold Creat Data More Than 15 Days, Will Be Delete..." << std::endl;
          std::cout << "Delete Fold Name:" << DelFoldName << std::endl;
          sleep(1);
          strcat(command, DelFoldName.c_str());
          system(command);
        }
      }
    }
  }
}

bool FolderCheck(const char *folderPath)
{
  struct stat info;
  if (stat(folderPath, &info) != 0)
  {
    std::cout << "Pub Image Save Path:" << folderPath << std::endl;
    char command[100] = "mkdir -p ";
    strcat(command, folderPath);
    system(command);
    return false;
  }
  return (info.st_mode & S_IFDIR) != 0;
}