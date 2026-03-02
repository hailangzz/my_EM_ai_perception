#ifndef _COMMON_UTIL_HPP_
#define _COMMON_UTIL_HPP_

#include <algorithm>
#include <chrono>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#include <boost/filesystem.hpp>

unsigned long long GetMicroSecond();
void MakeDir(std::string &path);
bool FolderCheck(const char *folderPath);
void DelCheckDir(std::string &directory_path);

#endif