#include "sub_pub_callback.hpp"

SubPubCallback::SubPubCallback(ros::NodeHandle &nodeHandle) : GNodeHandle_("~")
{
  this->GNodeHandle_ = nodeHandle;

  int ret = SubPubCallbackInit();
}

SubPubCallback::~SubPubCallback()
{
}

void SubPubCallback::ImageCallback(const sensor_msgs::ImageConstPtr &msg)
{
  if (nullptr == msg)
  {
    std::cout << "--- Error, img_msg is nullptr" << std::endl;
    return;
  }

  try
  {
    ImagePtr_ = cv_bridge::toCvCopy(msg, "rgb8");
  }
  catch (cv_bridge::Exception &e)
  {
    printf("=== Error, cv_bridge exception: %s. \n", e.what());
    return;
  }

  if (ImageCallbackFlag_)
  {
    DeviceImage_ = ImagePtr_->image;
    ImageCallbackFlag_ = false;
  }

  return;
}

int SubPubCallback::SubPubCallbackInit()
{

  ImageSub_ = GNodeHandle_.subscribe("/device_0/color/image_raw", BufferSize_, &SubPubCallback::ImageCallback, this);
  return 1;
}