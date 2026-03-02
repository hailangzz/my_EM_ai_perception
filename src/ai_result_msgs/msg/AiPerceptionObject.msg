Header header                                 # 时间戳 和 frame_id
string ObjectType                             # 类型("person", "escalator", ...)
sensor_msgs/PointCloud2 ObjectPointCloud      # 对应的点云
bool ObjectMoveState                          # 目标运动状态(true:运动, false:静止)
float32 ObjectSpeed                           # 目标速度 
geometry_msgs/Vector3 ObjectOrientations      # 目标朝向
geometry_msgs/Polygon MaskPolygon             # 目标轮廓Mask
