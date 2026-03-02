# 垃圾巡检功能
1. **代码简介:**
```
- ai_result_msgs   
  #自定义ros相关数据格式

- object_detection  
  #垃圾检测与处理代码

- obstacle_detection  
  #障碍物检测与处理代码
```

2. **编译运行:**

`catkin_make install --pkg ai_result_msgs`

`catkin_make install`

`source install/setup.bash`

`roslaunch object_detection object_detection.launch`

`roslaunch obstacle_detection obstacle_detection_release.launch`

3. **算法集成到大仓库:**

- [首先拉取子模块代码并修改，然后上传] 

`git clone http://192.168.9.61/zhangmiao/ai_perception.git`

`git checkout dev/1.0.0`

`修改代码....`

`git add .`

`git commit -am "description"`

`git push origin dev/1.0.0`

- [增加子模块到大算法仓库] 

`git submodule add -b dev/1.0.0 -f --name algorithm/tool/ai_perception ssh://git@192.168.9.61:10022/zhangmiao/ai_perception.git algorithm/tool/ai_perception`
