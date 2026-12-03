# Orbbec Circle Detection (Legacy C++)

> **Status:** Historical code written in **February 2026**, during the Orbbec SDK integration stage of this project (after the flight-controller migration to Kakute H7 / ArduPilot). Preserved for provenance — **not the main entry point** of the current Python stack.
>
> **Note:** this module contains the project's **Hough-circle detection** implementation (`image_processor.cpp:92`, `cv::HoughCircles` with `HOUGH_GRADIENT`). The current Python stack uses HSV segmentation + contour/ellipse fitting instead; both approaches are kept to show the algorithm evolution.
>
> Build requires OrbbecSDK v1 (`libobsensor`) and OpenCV. On a machine without the SDK this module is documentation-only.

---

## 项目描述（原始文档）

本项目使用奥比中光（Orbbec）官方SDK v1和OpenCV库，实现了通过深度相机获取彩色图像和深度图像，并使用霍夫变换检测图像中的黑色圆环的功能。项目采用模块化设计，包括SDK初始化、数据采集、图像处理和结果输出四个主要模块。

## 功能特点

- 实时获取彩色图像和深度图像
- 实时检测黑色圆环
- 输出圆环的中心坐标和半径信息
- 支持将结果保存到CSV文件
- 显示原始彩色图像、深度图像和检测结果
- 提供检测统计信息

## 环境要求

- Ubuntu 24.04 LTS
- Orbbec SDK v1
- OpenCV 4.0+
- CMake 3.10+
- C++11 兼容编译器

## 安装步骤

### 1. 安装依赖

```bash
# 安装OpenCV和CMake
sudo apt-get update
sudo apt-get install libopencv-dev cmake

# 安装Orbbec SDK v1
# 请参考官方文档下载并安装Orbbec SDK v1
# https://www.orbbec.com.cn/developers/
```

### 2. 克隆项目

```bash
git clone <repository-url>
cd orbbec_circle_detection
```

## 编译和运行步骤

```bash
# 创建构建目录
mkdir -p build
cd build

# 配置CMake
cmake ..

# 编译
make -j4

# 运行程序
./orbbec_circle_detection

# 操作说明：
# 1. 程序会自动初始化Orbbec相机并开始获取图像
# 2. 实时检测黑色圆环并在窗口中显示结果
# 3. 按 'q' 或 'Esc' 键退出程序
```

## 测试和优化建议

### 1. 光照条件测试

- **明亮环境**：在充足的自然光或人工光源下测试，调整相机曝光参数
- **昏暗环境**：在光线较暗的环境下测试，可能需要增加相机曝光时间
- **不均匀光照**：在光照不均匀的环境下测试，观察检测效果

### 2. 圆环参数测试

- **不同大小**：测试不同半径的黑色圆环
- **不同位置**：测试圆环在图像不同位置的检测效果
- **多个圆环**：测试同时存在多个圆环的检测效果

### 3. 性能优化

- **调整图像处理参数**：根据实际场景调整以下参数：
  - 高斯模糊大小
  - Canny边缘检测阈值
  - 霍夫圆检测参数

- **帧率优化**：
  - 减少图像处理分辨率
  - 优化算法，减少计算量
  - 使用多线程处理

## 故障排除

### 1. 相机无法识别

- 检查USB连接
- 安装Orbbec udev规则
- 确保相机驱动正确安装

### 2. 检测效果不佳

- 调整光照条件
- 修改图像处理参数
- 确保圆环是黑色且边缘清晰

### 3. 程序崩溃

- 检查内存使用情况
- 确保依赖库版本兼容
- 查看日志输出，定位错误原因

## 项目结构

```
orbbec_circle_detection/
├── CMakeLists.txt        # CMake配置文件
├── README.md             # 项目说明文件
├── main.cpp              # 主程序
├── orbbec_initializer.h  # SDK初始化模块头文件
├── orbbec_initializer.cpp# SDK初始化模块实现
├── data_collector.h      # 数据采集模块头文件
├── data_collector.cpp    # 数据采集模块实现
├── image_processor.h     # 图像处理模块头文件
├── image_processor.cpp   # 图像处理模块实现
├── result_output.h       # 结果输出模块头文件
└── result_output.cpp     # 结果输出模块实现
```

## 许可证

本项目采用MIT许可证。
