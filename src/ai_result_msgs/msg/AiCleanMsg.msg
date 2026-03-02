# 话题名 "/AiCleanMsgPub"
# 说明 不可清扫的垃圾要拍照存文件，可清扫的则不用照片
std_msgs/Time time                          # 时间戳
geometry_msgs/PoseStamped[] pose            # 位置
bool[] is_clean                             # 是否可清扫
string photo_uuid                           # 垃圾物图片 默认存储在/home/robot/resource/picture/下，以uuid命名
string[] type                               # 描述 (目标类别"solid", "uncleanable", "liquid")
