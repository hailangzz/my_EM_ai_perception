#include "common_util.hpp"

std::string date_time(std::time_t posix)
{
  char buf[20];  // big enough for 2015-07-08 10:06:51\0
  std::tm tp = *std::localtime(&posix);
  return {buf, std::strftime(buf, sizeof(buf), "%F.%H-%M-%S", &tp)};
}

std::string stamp()
{
  using namespace std;
  using namespace std::chrono;

  // get absolute wall time
  auto now = system_clock::now();

  // find the number of milliseconds
  auto ms = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;

  // build output string
  std::ostringstream oss;
  oss.fill('0');

  // convert absolute time to time_t seconds
  // and convert to "date time"
  oss << date_time(system_clock::to_time_t(now));
  oss << '.' << setw(3) << ms.count();
  return oss.str();
}

float MinIou(int XMin1, int YMin1, int XMax1, int YMax1, int XMin2, int YMin2, int XMax2, int YMax2)
{
  int MinX = (XMin1 > XMin2) ? XMin1 : XMin2;
  int MinY = (YMin1 > YMin2) ? YMin1 : YMin2;
  int MaxX = (XMax1 > XMax2) ? XMax2 : XMax1;
  int MaxY = (YMax1 > YMax2) ? YMax2 : YMax1;

  int Width = ((MaxX - MinX) > 0) ? (MaxX - MinX) : 0;
  int Heigth = ((MaxY - MinY) > 0) ? (MaxY - MinY) : 0;

  float iou = Width * Heigth;
  float area1 = (XMax1 - XMin1) * (YMax1 - YMin1);
  float area2 = (XMax2 - XMin2) * (YMax2 - YMin2);
  iou = iou / std::min(area1, area2);

  return iou;
}

char* ShowName(int& ClassifyResult)
{
  char* name = new char[32];
  if (0 == ClassifyResult)
  {
    strcpy(name, "WIRE");
  }
  else if (1 == ClassifyResult)
  {
    strcpy(name, "PAPER");
  }
  else if (2 == ClassifyResult)
  {
    strcpy(name, "OTS");
  }
  else if (3 == ClassifyResult)
  {
    strcpy(name, "===");
  }
  else if (4 == ClassifyResult)
  {
    strcpy(name, "===");
  }
  else if (5 == ClassifyResult)
  {
    strcpy(name, "===");
  }
  else
  {
    strcpy(name, "Error");
  }
  return name;
}

unsigned long long GetMicroSecond()
{
  timespec time;
  clock_gettime(CLOCK_MONOTONIC, &time);
  return (time.tv_sec * 1000 + (time.tv_nsec / (1000 * 1000)));
}

void MakeDir(std::string& path)
{
  struct timeval now_time;
  gettimeofday(&now_time, NULL);
  time_t tt = now_time.tv_sec;
  tm* temp = localtime(&tt);
  char time_str[256] = {0};
  sprintf(time_str, "%s/Image_%04d_%02d_%02d_%02d_%02d_%02d", path.c_str(), temp->tm_year + 1900, temp->tm_mon + 1, temp->tm_mday, temp->tm_hour, temp->tm_min, temp->tm_sec);
  auto oldmask = umask(0);
  path = time_str;
  mkdir(path.c_str(), 0777);
  umask(oldmask);
  path += "/";
  std::cout << "Detect Save Image Path:" << path << std::endl;
}

void DelCheckDir(std::string& directory_path)
{
  namespace fs = boost::filesystem;
  auto now = std::chrono::system_clock::now();
  std::time_t now_time = std::chrono::system_clock::to_time_t(now);
  std::tm* now_tm = std::localtime(&now_time);
  std::string DelFoldName;
  int current_num = int(now_tm->tm_year + 1900) * 360 + int(now_tm->tm_mon + 1) * 30 + int(now_tm->tm_mday);
  for (const auto& entry : fs::directory_iterator(directory_path)) 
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

bool FolderCheck(const char* folderPath)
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