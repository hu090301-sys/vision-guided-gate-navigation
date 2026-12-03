#ifndef RESULT_OUTPUT_H
#define RESULT_OUTPUT_H

#include <opencv2/opencv.hpp>
#include <fstream>

class ResultOutput {
private:
    std::ofstream outputFile;
    bool saveToFile;
    
public:
    ResultOutput();
    ~ResultOutput();
    
    // 打开输出文件
    bool openFile(const std::string &filename);
    
    // 关闭输出文件
    void closeFile();
    
    // 设置是否保存到文件
    void setSaveToFile(bool save);
    
    // 输出圆环信息
    void outputCircleInfo(const std::vector<cv::Vec3f> &circles, int frameCount);
    
    // 输出统计信息
    void outputStats(int totalFrames, int framesWithCircles, int totalCircles);
};

#endif // RESULT_OUTPUT_H