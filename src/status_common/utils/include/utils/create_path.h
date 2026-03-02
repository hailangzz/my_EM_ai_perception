#ifndef CREATE_PATH_H_
#define CREATE_PATH_H_

#include <stdlib.h>

#include <boost/filesystem.hpp>

#include "logging.h"

inline bool CreateProcess(const boost::filesystem::path& file_path, const boost::filesystem::path& default_path,
                          std::string& real_path) {
  bool created_done = false;
  if (file_path.is_absolute()) {
    try {
      created_done = boost::filesystem::create_directory(file_path);
      if (created_done) {
        real_path = file_path.c_str();
      }

    } catch (boost::filesystem::filesystem_error e) {
      MLOG_WARN("%s", e.what());
      if (boost::filesystem::exists(default_path)) {
        MLOG_INFO("file path is already exist.");
        real_path = default_path.c_str();
        return true;
      } else {
        try {
          MLOG_INFO("Try to make default path.");
          bool ret = boost::filesystem::create_directory(default_path);
          if (ret) {
            MLOG_INFO("Default path build success.");
            real_path = default_path.c_str();
            return true;
          }

        } catch (boost::filesystem::filesystem_error e) {
          MLOG_WARN("Default path build failed.");
          MLOG_WARN("%s", e.what());
          return false;
        }
      }
    }
  }
  return created_done;
}

inline bool CreatePath(const std::string& file_path_name, const std::string& default_path_name,
                       std::string& real_path) {
  boost::filesystem::path file_path(file_path_name);
  boost::filesystem::path default_path(default_path_name);
  if (boost::filesystem::exists(file_path)) {
    real_path = file_path_name;
    MLOG_INFO("file path is already exist.");
    return true;
  } else {
    if (file_path.is_absolute()) {
      MLOG_INFO("file path is is_absolute.");
      return CreateProcess(file_path, default_path, real_path);
    } else {
      MLOG_INFO("file path is is_relative.");
      std::string relative_path = std::string("/") + file_path_name;
      std::string path = (getenv("HOME") + relative_path).c_str();
      boost::filesystem::path new_path(path);
      if(boost::filesystem::exists(new_path)){
        MLOG_INFO("file path is already exist.");
        real_path = new_path.c_str();
        return true;
      }
      return CreateProcess(new_path, default_path, real_path);
    }
  }

  return false;
}

#endif