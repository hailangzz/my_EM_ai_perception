//
// Created by andy on 19-7-6.
//
#include <functional>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <algorithm>
#include <dirent.h>
#include <glog/logging.h>

#ifndef DRAGONFLY_READER_UTILS_H
#define DRAGONFLY_READER_UTILS_H

/*
 * Case Sensitive Implementation of startsWith()
 * It checks if the string 'mainStr' starts with given string 'toMatch'
 */
inline bool startsWith(std::string mainStr, std::string toMatch)
{
  // std::string::find returns 0 if toMatch is found at starting
  if(mainStr.find(toMatch) == 0)
    return true;
  else
    return false;
}

/*
 * Case Insensitive Implementation of startsWith()
 * It checks if the string 'mainStr' starts with given string 'toMatch'
 */
bool startsWithCaseInsensitive(std::string mainStr, std::string toMatch)
{
  // Convert mainStr to lower case
  std::transform(mainStr.begin(), mainStr.end(), mainStr.begin(), ::tolower);
  // Convert toMatch to lower case
  std::transform(toMatch.begin(), toMatch.end(), toMatch.begin(), ::tolower);

  if(mainStr.find(toMatch) == 0)
    return true;
  else
    return false;
}


void read_directory(const std::string& name, std::vector<std::string>& v, std::function<bool(std::string)> check)
{
    DIR* dirp = opendir(name.c_str());
    struct dirent * dp;
    while ((dp = readdir(dirp)) != NULL) {
        if(!check(dp->d_name))
        {
          continue;
        }

        v.push_back(dp->d_name);
    }
    closedir(dirp);
}

inline bool file_exists(const std::string& name) {
    return ( access( name.c_str(), F_OK ) != -1 );
}

inline long parse_img_timestamp(std::string name)
{
  return std::atol(name.substr(13, 13).c_str()) + 20; //time delay
}

cv::Mat read_img(std::string path)
{
  // return YUV color image
  cv::Mat image_yuv;

  std::fstream f1(path, std::ios::in|std::ios::binary);
  if(!f1.is_open())
  {
    LOG(INFO) << "failed to open " << path;
  }
  else
  {
    // f1.seekg(0, std::ios_base::end);
    // auto size = f1.tellg();

    // todo: filesize check
    size_t size = (DEFAULT_IMAGE_FULL_WIDTH * DEFAULT_IMAGE_FULL_HEIGHT * 3 / 2);

    std::string str(size, '\0'); // construct string to stream size
    f1.seekg(0);
    f1.read(&str[0], size);
    f1.close();

    image_yuv.create(DEFAULT_IMAGE_FULL_HEIGHT * 3 / 2, DEFAULT_IMAGE_FULL_WIDTH, CV_8UC1);
    memcpy(image_yuv.data, &str[0], size);

    //cv::cvtColor(image_yuv, img, CV_YUV2BGR_I420);
    //cv::cvtColor(img, img, CV_BGR2GRAY);
  }

  return image_yuv;
}


cv::Mat read_gray_img(std::string path)
{
  //return Y component (grayscale image)
  cv::Mat img;

  std::fstream f1(path, std::ios::in|std::ios::binary);
  if(!f1.is_open())
  {
    LOG(INFO) << "failed to open " << path;
  }
  else
  {
    // f1.seekg(0, std::ios_base::end);
    // auto size = f1.tellg();

    // todo: filesize check
    size_t size = (DEFAULT_IMAGE_FULL_WIDTH * DEFAULT_IMAGE_FULL_HEIGHT);


    std::string str(size, '\0'); // construct string to stream size
    f1.seekg(0);
    f1.read(&str[0], size);
    f1.close();

    img.create(720, 1280, CV_8UC1);
    memcpy(img.data, &str[0], size);

  }

  return img;
}




#endif //DRAGONFLY_READER_UTILS_H
