# common
公共代码仓
## 1 环境说明
ROS1.0 Noetic C++11
## 2 模块说明
|序号|模块|说明|
|:--:|:---------|:------------------------------------|
|1   |common   |包含公共函数、变量等定义的Package|
|2   |common_msgs|包含公共消息的Package|
|3   |module_status|包含各模块上报状态日志的基础类Package|
|4   |example|包含仓库中定义的类、函数、变量的使用示例|

## 3 使用示例
模块状态日志的使用示例： example/src/module_status

1 通过配置文件初始化功能模块 

  设置状态配置文件路径，完成模块状态功能的初  
common::ModuleStatus::Initialize("status.yaml");


2 在需要设置状态变量地方设置状态值  
MODULE_STATUS_SET(11, true);

状态配置文件status.yaml

```
module_name example 10
0 fatal fatal0
1 fatal fatal1
16 error error16
17 error error17
24 warn warn24
25 warn warn25
32 info info32
33 info info33
```
状态配置说明  
-module_name 模块名(example) 发布频率(10)  
-状态位索引(0) 状态等级(fatal) 状态描述(fatal0)  
如配状态配置表时，需保证每种状态都按整字节储存:
状态位索引开始位置需取8的整倍数，结束位置由下个状态的开始位计算得到.  
如上表中状态位start、end的位置及占用字节如下：  
|状态|开始位|结束位|开始字节|结束字节|
|:---:|:---:|:---:|:---:|:---:|  
|fatal|  0  |  15 |  1  |  2  |  
|error|  16 |  23 |  3  |  3  |  
|warn |  24 |  31 |  4  |  4  |  
|info |  32 |  39 |  5  |  5  |  

状态位索引开始位置取8的整数倍，即可避免一个字节保存两种状态的情况发生.