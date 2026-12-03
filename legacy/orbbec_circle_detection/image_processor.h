#ifndef IMAGE_PROCESSOR_H
#define IMAGE_PROCESSOR_H

#include <opencv2/opencv.hpp>

class ImageProcessor {
private:
    // 图像处理参数
    int blurSize;
    int cannyThreshold1;
    int cannyThreshold2;
    double houghDp;
    double houghMinDist;
    double houghParam1;
    double houghParam2;
    int houghMinRadius;
    int houghMaxRadius;
    
public:
    ImageProcessor();
    ~ImageProcessor();
    
    // 设置参数
    void setParams(int blurSize, int cannyThreshold1, int cannyThreshold2, 
                   double houghDp, double houghMinDist, double houghParam1, 
                   double houghParam2, int houghMinRadius, int houghMaxRadius);
    
    // 预处理图像
    cv::Mat preprocessImage(const cv::Mat &input);
    
    // 检测黑色圆环
    std::vector<cv::Vec3f> detectBlackCircles(const cv::Mat &input);
    
    // 在图像上绘制检测结果
    cv::Mat drawCircles(const cv::Mat &input, const std::vector<cv::Vec3f> &circles);
};

#endif // IMAGE_PROCESSOR_H