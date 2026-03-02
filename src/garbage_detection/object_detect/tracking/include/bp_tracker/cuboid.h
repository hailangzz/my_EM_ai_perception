//
// Created by mikaa-mi on 20-2-10.
//

#ifndef YOLO_RELEASE_CUBOID_H
#define YOLO_RELEASE_CUBOID_H

namespace beyondtrack {
typedef struct ObjectCuboid_ {
  double avg_l, avg_h, avg_w;
  double sz_ub_l, sz_ub_h, sz_ub_w;
  double sz_lb_l, sz_lb_h, sz_lb_w;

  ObjectCuboid_() = default;

  ObjectCuboid_(double avg_car_sz[3], double sz_ub[3], double sz_lb[3]) {
    avg_l = avg_car_sz[0];
    avg_h = avg_car_sz[1];
    avg_w = avg_car_sz[2];
    sz_ub_l = sz_ub[0];
    sz_ub_h = sz_ub[1];
    sz_ub_w = sz_ub[2];
    sz_lb_l = sz_lb[0];
    sz_lb_h = sz_lb[1];
    sz_lb_w = sz_lb[2];
  }

} ObjectCuboid;
} // namespace beyondtrack
#endif // YOLO_RELEASE_CUBOID_H
