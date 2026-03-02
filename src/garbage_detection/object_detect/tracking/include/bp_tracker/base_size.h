//
// Created by mikaa-mi on 20-2-10.
//

#ifndef YOLO_RELEASE_BASE_SIZE_H
#define YOLO_RELEASE_BASE_SIZE_H

#include "cuboid.h"
#include <string>
namespace beyondtrack {
class BaseSize {
public:
  static ObjectCuboid GetBaseCuboid(const std::string &label) {
    if (label == "car") {
      double avg_car_sz[3] = {4.3, 2, 2};
      double car_sz_ub[3] = {34, 31.5, 31.5};
      double car_sz_lb[3] = {-34, -31.5, -31.5};
      return {avg_car_sz, car_sz_ub, car_sz_lb};
    } else if(label == "person") {
        double avg_car_sz[3] = {1, 1.7, 0.8};
        double car_sz_ub[3] = {34, 31.5, 31.5};
        double car_sz_lb[3] = {-34, -31.5, -31.5};
        return {avg_car_sz, car_sz_ub, car_sz_lb};
    } else if(label == "truck") {
        double avg_car_sz[3] = {6, 3, 3};
        double car_sz_ub[3] = {34, 31.5, 31.5};
        double car_sz_lb[3] = {-34, -31.5, -31.5};
        return {avg_car_sz, car_sz_ub, car_sz_lb};
    }
    return {};
  }

private:
};

} // namespace beyondtrack

#endif // YOLO_RELEASE_BASE_SIZE_H
