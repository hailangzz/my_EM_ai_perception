/*
 * @Author: mikaa
 * @Date: 2022-09-14 07:36:36
 * @LastEditors: mikaa
 * @LastEditTime: 2022-09-19 09:50:33
 */
#include "utils/tictoc.h"

using namespace loc_utils;

TicToc::TicToc() { tic(); }

TicToc::TicToc(bool _disp) {
  disp_ = _disp;
  tic();
}

TicToc::~TicToc() {}