#ifndef DATA_COLLECTOR_H
#define DATA_COLLECTOR_H

#include <libobsensor/ObSensor.hpp>
#include <opencv2/opencv.hpp>
#include <memory>

using namespace ob;

class DataCollector {
private:
    std::shared_ptr<Pipeline> pipeline;
    
public:
    DataCollector(std::shared_ptr<Pipeline> pipeline);
    ~DataCollector();
    
    // 同步获取深度图和彩色图
    bool getFrames(cv::Mat &colorFrame, cv::Mat &depthFrame);
    
    // 将OB帧转换为OpenCV Mat
    cv::Mat convertToMat(const std::shared_ptr<Frame> &frame);
};

#endif // DATA_COLLECTOR_H