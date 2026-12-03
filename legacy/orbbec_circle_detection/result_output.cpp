#include "result_output.h"
#include <iostream>
#include <chrono>
#include <iomanip>

ResultOutput::ResultOutput() {
    saveToFile = false;
}

ResultOutput::~ResultOutput() {
    if(outputFile.is_open()) {
        outputFile.close();
    }
}

bool ResultOutput::openFile(const std::string &filename) {
    outputFile.open(filename, std::ios::out | std::ios::trunc);
    if(!outputFile.is_open()) {
        std::cerr << "Failed to open output file: " << filename << std::endl;
        return false;
    }
    
    // 写入文件头
    outputFile << "Frame Count,Timestamp,Circle Count,X,Y,Radius" << std::endl;
    saveToFile = true;
    return true;
}

void ResultOutput::closeFile() {
    if(outputFile.is_open()) {
        outputFile.close();
        saveToFile = false;
    }
}

void ResultOutput::setSaveToFile(bool save) {
    saveToFile = save;
}

void ResultOutput::outputCircleInfo(const std::vector<cv::Vec3f> &circles, int frameCount) {
    // 获取当前时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    
    // 输出到控制台
    std::cout << "Frame " << frameCount << ", Timestamp: " << timestamp 
              << ", Circle Count: " << circles.size() << std::endl;
    
    for(size_t i = 0; i < circles.size(); i++) {
        cv::Vec3f circle = circles[i];
        int x = cvRound(circle[0]);
        int y = cvRound(circle[1]);
        int r = cvRound(circle[2]);
        
        std::cout << "  Circle " << i+1 << ": X=" << x << ", Y=" << y << ", Radius=" << r << std::endl;
        
        // 输出到文件
        if(saveToFile && outputFile.is_open()) {
            outputFile << frameCount << "," << timestamp << "," << circles.size() 
                       << "," << x << "," << y << "," << r << std::endl;
        }
    }
}

void ResultOutput::outputStats(int totalFrames, int framesWithCircles, int totalCircles) {
    // 输出到控制台
    std::cout << "\n=== Statistics ===" << std::endl;
    std::cout << "Total Frames: " << totalFrames << std::endl;
    std::cout << "Frames with Circles: " << framesWithCircles << std::endl;
    std::cout << "Total Circles Detected: " << totalCircles << std::endl;
    if(totalFrames > 0) {
        double detectionRate = static_cast<double>(framesWithCircles) / totalFrames * 100.0;
        std::cout << "Detection Rate: " << std::fixed << std::setprecision(2) << detectionRate << "%" << std::endl;
    }
    
    // 输出到文件
    if(saveToFile && outputFile.is_open()) {
        outputFile << "\n=== Statistics ===" << std::endl;
        outputFile << "Total Frames: " << totalFrames << std::endl;
        outputFile << "Frames with Circles: " << framesWithCircles << std::endl;
        outputFile << "Total Circles Detected: " << totalCircles << std::endl;
        if(totalFrames > 0) {
            double detectionRate = static_cast<double>(framesWithCircles) / totalFrames * 100.0;
            outputFile << "Detection Rate: " << std::fixed << std::setprecision(2) << detectionRate << "%" << std::endl;
        }
    }
}