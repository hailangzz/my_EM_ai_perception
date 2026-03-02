/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#pragma once

#include <Eigen/Dense>
#include <piauto_common/object.h>

//namespace piauto {
//namespace perception {

#define DISALLOW_COPY_AND_ASSIGN(classname) \
  classname(const classname &) = delete;    \
  classname &operator=(const classname &) = delete;

class BaseFilter {
 public:
  BaseFilter() : name_("BaseFilter") {}
  virtual ~BaseFilter() {}
  virtual void Init(const Object& object) = 0;
  virtual Eigen::VectorXd Predict(double time_diff) = 0;
  virtual Eigen::VectorXd UpdateWithObject(Object& new_object,
                                           double time_diff) = 0;
  virtual void GetState(Eigen::Vector3d* anchor_point,
                        Eigen::Vector3d* velocity) = 0;
  virtual Eigen::Matrix4d GetCovarianceMatrix() = 0;
  std::string Name() { return name_; }

 protected:
  std::string name_;

 private:
  DISALLOW_COPY_AND_ASSIGN(BaseFilter);
};

//}  // namespace perception
//}  // namespace piauto
