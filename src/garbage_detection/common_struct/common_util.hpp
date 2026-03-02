#ifndef _COMMON_UTIL_HPP_
#define _COMMON_UTIL_HPP_

#include <ctime>
#include <string>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include <cstring>

#include <sys/time.h>
#include <sys/stat.h>
#include <unistd.h>

#include <boost/filesystem.hpp>

std::string date_time(std::time_t posix);
std::string stamp();
float MinIou(int XMin1, int YMin1, int XMax1, int YMax1, int XMin2, int YMin2, int XMax2, int YMax2);
char* ShowName(int& ClassifyResult);
unsigned long long GetMicroSecond();
void MakeDir(std::string &path);
bool FolderCheck(const char* folderPath);
void DelCheckDir(std::string& directory_path);

#endif