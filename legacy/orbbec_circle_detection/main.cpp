#include "orbbec_initializer.h"
#include "data_collector.h"
#include "image_processor.h"
#include "result_output.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <string>

int main(int argc, char **argv) {
    try {
        // 初始化SDK
        std::cout << "Initializing Orbbec SDK..." << std::endl;
        OrbbecInitializer initializer;
        
        // 启动管道
        if(!initializer.startPipeline()) {
            std::cerr << "Failed to start pipeline!" << std::endl;
            return EXIT_FAILURE;
        }
        
        // 获取管道
        auto pipeline = initializer.getPipeline();
        
        // 初始化数据采集器
        DataCollector collector(pipeline);
        
        // 初始化图像处理
        ImageProcessor processor;
        
        // 初始化结果输出
        ResultOutput output;
        
        // 打开输出文件
        std::string outputFilename = "circle_detection_results.csv";
        if(!output.openFile(outputFilename)) {
            std::cerr << "Failed to open output file, will only output to console!" << std::endl;
        }
        
        // 统计信息
        int totalFrames = 0;
        int framesWithCircles = 0;
        int totalCircles = 0;
        
        // 窗口名称
        const std::string colorWindowName = "Color Image";
        const std::string depthWindowName = "Depth Image";
        const std::string resultWindowName = "Detection Result";
        
        // 创建窗口
        cv::namedWindow(colorWindowName, cv::WINDOW_AUTOSIZE);
        cv::namedWindow(depthWindowName, cv::WINDOW_AUTOSIZE);
        cv::namedWindow(resultWindowName, cv::WINDOW_AUTOSIZE);
        
        std::cout << "Press 'q' to quit..." << std::endl;
        
        // 主循环
        while(true) {
            // 采集帧
            cv::Mat colorFrame, depthFrame;
            if(!collector.getFrames(colorFrame, depthFrame)) {
                std::cerr << "Failed to get frames!" << std::endl;
                continue;
            }
            
            totalFrames++;
            
            // 检测黑色圆环
            std::vector<cv::Vec3f> circles = processor.detectBlackCircles(colorFrame);
            
            // 输出结果
            output.outputCircleInfo(circles, totalFrames);
            
            // 更新统计信息
            if(!circles.empty()) {
                framesWithCircles++;
                totalCircles += circles.size();
            }
            
            // 绘制结果
            cv::Mat resultFrame = processor.drawCircles(colorFrame, circles);
            
            // 显示图像
            if(!colorFrame.empty()) {
                cv::imshow(colorWindowName, colorFrame);
            }
            if(!depthFrame.empty()) {
                cv::imshow(depthWindowName, depthFrame);
            }
            if(!resultFrame.empty()) {
                cv::imshow(resultWindowName, resultFrame);
            }
            
            // 处理按键
            char key = cv::waitKey(1);
            if(key == 'q' || key == 27) {
                break;
            }
        }
        
        // 输出统计信息
        output.outputStats(totalFrames, framesWithCircles, totalCircles);
        
        // 关闭输出文件
        output.closeFile();
        
        // 关闭窗口
        cv::destroyAllWindows();
        
        std::cout << "Program exited successfully!" << std::endl;
        return EXIT_SUCCESS;
    } catch(std::exception &e) {
        std::cerr << "Main program error: " << e.what() << std::endl;
        return EXIT_FAILURE;
    }
}