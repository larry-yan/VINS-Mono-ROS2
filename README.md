# VINS-Mono-ROS2

## 文件说明

[README.md](/F:/VINS-Mono-Learning-master/README.md) 顶部有 ROS 2 Jazzy 的编译和启动说明。

[tum.launch.py](/F:/VINS-Mono-Learning-master/vins_estimator/launch/tum.launch.py) 是 TUM VI 的 ROS 2 启动文件。

[euroc.launch.py](/F:/VINS-Mono-Learning-master/vins_estimator/launch/euroc.launch.py) 是 EuRoC 的 ROS 2 启动文件。

[figures](/F:/VINS-Mono-Learning-master/figures) 里有节点图、话题图和绘图源码

## 数据集网盘链接

通过网盘分享的文件：tumvi_corridor4_ros2.zip
链接: https://pan.baidu.com/s/1mHqoMSsB6dLIVVNi1dXNQw?pwd=cb7m 提取码: cb7m 

## ROS 2 Jazzy 启动

此版本以 Ubuntu 24.04 和 ROS 2 Jazzy 为目标，使用 `ament_cmake`、OpenCV 4 和 Ceres 2.2。原项目学习笔记仍附在文末。ROS 2 接口参考社区移植。 [VINS-MONO-ROS2 Jazzy 源码](https://github.com/dongbo19/VINS-MONO-ROS2/tree/b83b9b67980b790c6481e75851c5956c80a63e9a)

### 编译

在 Ubuntu 终端执行。若项目在 WSL 的 Windows F 盘上，将变量 `vins_source` 设为 `/mnt/f/VINS-Mono-Learning-master`，否则改为源码目录的实际路径。

```bash
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions python3-rosdep
source /opt/ros/jazzy/setup.bash
vins_source=/mnt/f/VINS-Mono-Learning-master
mkdir -p ~/vins_ros2_ws
cd ~/vins_ros2_ws
rosdep install --from-paths "$vins_source" --ignore-src --rosdistro jazzy -r -y
MAKEFLAGS=-j2 colcon build --base-paths "$vins_source" --executor sequential
```

初次使用 rosdep 时，先执行 `sudo rosdep init` 和 `rosdep update`。使用普通构建可将二进制、配置和回环词典安装到 Ubuntu 工作区。

### 运行 EuRoC

在两个新终端中分别加载 ROS 2 和工作区环境。

```bash
source /opt/ros/jazzy/setup.bash
source ~/vins_ros2_ws/install/setup.bash
```

终端一启动特征跟踪、VIO、回环和 RViz2。

```bash
ros2 launch vins_estimator euroc.launch.py
```

没有桌面环境时可加 `rviz:=false`。默认输出目录为 `~/vins_output`，可以用 `output_path:=/你的绝对路径` 修改。

终端二播放 EuRoC 数据，输入话题为 `/cam0/image_raw` 和 `/imu0`。如果下载的是 ROS 1 格式的 `MH_01_easy.bag`，先安装 Rosbags 并转换。 [Rosbags 转换说明](https://ternaris.gitlab.io/rosbags/topics/convert.html)

```bash
rosbags-convert --src /path/to/MH_01_easy.bag --dst ~/MH_01_easy_ros2
ros2 bag play ~/MH_01_easy_ros2
```

使用其他相机或数据集时，把对应 OpenCV YAML 的绝对路径通过 `config_path:=/path/to/config.yaml` 传给同一个启动文件。已有 ROS 2 bag 可直接播放。

### 运行 TUM VI Corridor 4

ROS 2 启动文件 `tum.launch.py` 使用 `config/tum/tum_config.yaml` 的 512×512 鱼眼标定，订阅左相机 `/cam0/image_raw` 和 IMU `/imu0`。跟踪节点会通过 cv_bridge 将 `mono16` 图像转成 `mono8`。修改启动文件后重新执行上面的构建命令。

在 WSL 上，`G:\dataset-corridor4_512_16.bag` 通常位于 `/mnt/g/dataset-corridor4_512_16.bag`。安装 Rosbags 后执行一次转换，只保留单目 VIO 用到的话题。

`/mnt/g` 下找不到该文件时，可以在 WSL 中执行 `sudo mkdir -p /mnt/g` 和 `sudo mount -t drvfs -o ro G: /mnt/g`，以只读方式挂载 G 盘。

```bash
rosbags-convert --src /mnt/g/dataset-corridor4_512_16.bag \
  --dst ~/tumvi_corridor4_ros2 --include-topic /cam0/image_raw /imu0
```

两个终端都加载 ROS 2 和工作区环境，分别运行以下命令。

```bash
# 终端一
ros2 launch vins_estimator tum.launch.py output_path:="$HOME/vins_output/corridor4"

# 终端二
ros2 bag play "$HOME/tumvi_corridor4_ros2" --rate 0.25
```

快速验证轨迹输出时，可以在播放命令后加 `--start-offset 12`，从第 12 秒开始。

现有安装如果只有 `euroc.launch.py`，可以直接传入源码中的 TUM 配置。

```bash
ros2 launch vins_estimator euroc.launch.py \
  config_path:=/mnt/f/VINS-Mono-Learning-master/config/tum/tum_config.yaml \
  output_path:="$HOME/vins_output/corridor4"
```

## 原项目学习笔记

 VINS-Mono代码注释，仅供学习 

详细内容可参考微博
[VINS-Mono论文学习与代码解读——目录与参考](https://blog.csdn.net/qq_41839222/article/details/85793998)

Forked from VINS-Mono: https://github.com/HKUST-Aerial-Robotics/VINS-Mono  
29 Dec 2017: New features: Add map merge, pose graph reuse, online temporal calibration function, and support rolling shutter camera. 

---

# 目录

 [VINS-Mono论文翻译](https://blog.csdn.net/qq_41839222/article/details/85683373)

[VINS-Mono代码解读——启动文件launch与参数配置文件yaml介绍](https://blog.csdn.net/qq_41839222/article/details/86564879)


 [VINS-Mono代码解读——各种数据结构 sensor_msgs measurements](https://blog.csdn.net/qq_41839222/article/details/86030962)

 [VINS-Mono代码解读——视觉跟踪](https://blog.csdn.net/qq_41839222/article/details/85797156)

 [VINS-Mono理论学习——IMU预积分](https://blog.csdn.net/qq_41839222/article/details/86290941)

 [VINS-Mono代码解读——状态估计器流程](https://blog.csdn.net/qq_41839222/article/details/86293038)

 [VINS-Mono代码解读——视觉惯性联合初始化流程](https://blog.csdn.net/qq_41839222/article/details/88942414)

 [VINS-Mono理论学习——视觉惯性对齐与外参标定](https://blog.csdn.net/qq_41839222/article/details/89106128)

 [VINS-Mono理论学习——后端非线性优化](https://blog.csdn.net/qq_41839222/article/details/93593844)

 VINS-Mono理论学习——边缘化

 VINS-Mono代码解读——滑动窗口的非线性优化流程
 
 [VINS-Mono代码解读——回环检测与重定位](https://blog.csdn.net/qq_41839222/article/details/87878550)
 
 VINS-Mono代码解读——四自由度位姿图优化
 
 [TUM VIO数据集介绍与尝试](https://blog.csdn.net/qq_41839222/article/details/86180964)
 
  [Realsense D435i如何拿到IMU数据并顺利运行VINS-Mono](https://blog.csdn.net/qq_41839222/article/details/86552367)

---


## VINS介绍：

VINS是一种具有鲁棒性和通用性的单目视觉惯性状态估计器。  
该算法主要有以下几个模块：  
 1. 预处理  
&emsp; &emsp;1）图像特征光流跟踪  
&emsp; &emsp;2）IMU数据预积分  
 2. 初始化  
&emsp; &emsp;1）纯视觉Sfm  
&emsp; &emsp;2）Sfm与IMU预积分的松耦合  
 3. 基于滑动窗口的非线性优化  
 4. 回环检测与重定位  
 5. 四自由度位姿图优化  

![在这里插入图片描述](https://img-blog.csdnimg.cn/20190104194533165.png?x-oss-process=image/watermark,type_ZmFuZ3poZW5naGVpdGk,shadow_10,text_aHR0cHM6Ly9ibG9nLmNzZG4ubmV0L3FxXzQxODM5MjIy,size_16,color_FFFFFF,t_70)

----

## rqt_graph

node only
![在这里插入图片描述](https://img-blog.csdnimg.cn/20190108100859579.png?x-oss-process=image/watermark,type_ZmFuZ3poZW5naGVpdGk,shadow_10,text_aHR0cHM6Ly9ibG9nLmNzZG4ubmV0L3FxXzQxODM5MjIy,size_16,color_FFFFFF,t_70)


node all![在这里插入图片描述](https://img-blog.csdnimg.cn/20190108102632561.png?x-oss-process=image/watermark,type_ZmFuZ3poZW5naGVpdGk,shadow_10,text_aHR0cHM6Ly9ibG9nLmNzZG4ubmV0L3FxXzQxODM5MjIy,size_16,color_FFFFFF,t_70)

---

## 代码的文件目录

1、ar_demo：一个ar应用demo  
2、benchmark\_publisher：接收并发布数据集的基准值  
3、camera\_model  
&emsp; &emsp;calib：相机参数标定  
&emsp; &emsp;camera\_models：各种相机模型类  
&emsp; &emsp;chessboard：检测棋盘格  
&emsp; &emsp;gpl  
&emsp; &emsp;sparse\_graph  
&emsp; &emsp;intrinsic\_calib.cc：相机标定模块main函数  
4、config：系统配置文件存放处  
5、feature\_trackers：  
&emsp; &emsp;feature\_tracker\_node.cpp	ROS 节点函数，回调函数  
&emsp; &emsp;feature\_tracker.cpp	图像特征光流跟踪
6、pose\_graph：  
&emsp; &emsp;keyframe.cpp	关键帧选取、描述子计算与匹配   
&emsp; &emsp;pose\_graph.cpp 位姿图的建立与图优化  
&emsp; &emsp;pose\_graph\_node.cpp	ROS 节点函数，回调函数，主线程  
7、support\_files：帮助文档、Bow字典、Brief模板文件  
8、vins\_estimator   
&emsp; &emsp;factor：实现IMU、camera等残差模型  
&emsp; &emsp;initial：系统初始化，外参标定，SFM  
&emsp; &emsp;utility：相机可视化，四元数等数据转换  
&emsp;&emsp; estimator.cpp：紧耦合的VIO状态估计器实现  
&emsp;&emsp; estimator\_node.cpp：ROS 节点函数，回调函数， 主线程  
&emsp; &emsp;feature\_manager.cpp：特征点管理，三角化，关键帧等  
&emsp; &emsp;parameters.cpp：读取参数  

--------------------- 

参考笔记：

VINS论文推导及代码解析 by 崔华坤

[VINS技术路线与代码详解](https://blog.csdn.net/wangshuailpp/article/details/78461171) by 五行缺帅wangshuailpp

[VINS-Mono 学习笔记](https://zhuanlan.zhihu.com/p/36161028) by 童哲航

[VINS-Mono 代码解读](https://blog.csdn.net/u012871872/article/details/78128087?locationNum=8&fps=1) by  Rain-XIA

[VINS-mono详细解读](https://www.cnblogs.com/ilekoaiq/p/8836970.html)  by 极品巧克力

参考VINS代码注释：

https://github.com/castiel520/VINS-Mono	by [castiel520](https://github.com/castiel520)

https://github.com/QingSimon/VINS-Mono-code-annotation	by [QingSimon](https://github.com/QingSimon)

----
