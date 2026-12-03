#include "data_collector.h"

DataCollector::DataCollector(std::shared_ptr<Pipeline> pipeline) {
    this->pipeline = pipeline;
}

DataCollector::~DataCollector() {
}

bool DataCollector::getFrames(cv::Mat &colorFrame, cv::Mat &depthFrame) {
    try {
        // 等待帧集
        auto frameSet = pipeline->waitForFrames(1000);
        if(!frameSet) {
            std::cerr << "Wait for frames timeout!" << std::endl;
            return false;
        }
        
        // 获取彩色帧
        auto colorFrameObj = frameSet->colorFrame();
        if(colorFrameObj) {
            std::cout << "Color frame object found" << std::endl;
            colorFrame = convertToMat(colorFrameObj);
            if(colorFrame.empty()) {
                std::cerr << "Color frame conversion failed!" << std::endl;
            } else {
                std::cout << "Color frame conversion successful: " << colorFrame.cols << "x" << colorFrame.rows << std::endl;
            }
        } else {
            std::cerr << "Color frame object not found!" << std::endl;
        }
        
        // 获取深度帧
        auto depthFrameObj = frameSet->depthFrame();
        if(depthFrameObj) {
            std::cout << "Depth frame object found" << std::endl;
            depthFrame = convertToMat(depthFrameObj);
            if(depthFrame.empty()) {
                std::cerr << "Depth frame conversion failed!" << std::endl;
            } else {
                std::cout << "Depth frame conversion successful: " << depthFrame.cols << "x" << depthFrame.rows << std::endl;
            }
        } else {
            std::cerr << "Depth frame object not found!" << std::endl;
        }
        
        return true;
    } catch(Error &e) {
        std::cerr << "Get frames error: " << e.getMessage() << std::endl;
        return false;
    }
}

cv::Mat DataCollector::convertToMat(const std::shared_ptr<Frame> &frame) {
    cv::Mat mat;
    
    if(frame->type() == OB_FRAME_COLOR) {
        auto colorFrame = std::dynamic_pointer_cast<ColorFrame>(frame);
        if(colorFrame) {
            int width = colorFrame->width();
            int height = colorFrame->height();
            uint32_t format = colorFrame->format();
            
            std::cout << "Color frame format: " << format << std::endl;
            std::cout << "Color frame size: " << width << "x" << height << std::endl;
            
            if(format == OB_FORMAT_RGB888) {
                std::cout << "Using RGB888 format" << std::endl;
                mat = cv::Mat(height, width, CV_8UC3, (void*)colorFrame->data());
                cv::cvtColor(mat, mat, cv::COLOR_RGB2BGR);
            } else if(format == OB_FORMAT_YUYV) {
                std::cout << "Using YUYV format" << std::endl;
                mat = cv::Mat(height, width, CV_8UC2, (void*)colorFrame->data());
                cv::cvtColor(mat, mat, cv::COLOR_YUV2BGR_YUYV);
            } else if(format == OB_FORMAT_RGB888) {
                std::cout << "Using BGR888 format" << std::endl;
                mat = cv::Mat(height, width, CV_8UC3, (void*)colorFrame->data());
            } else if(format == 2) {
                std::cout << "Using format 2 (trying RGB888)" << std::endl;
                // 尝试将格式2作为RGB888处理
                mat = cv::Mat(height, width, CV_8UC3, (void*)colorFrame->data());
                cv::cvtColor(mat, mat, cv::COLOR_RGB2BGR);
            } else if(format == 3) {
                std::cout << "Using GRAY8 format (format code: " << format << ")" << std::endl;
                mat = cv::Mat(height, width, CV_8UC1, (void*)colorFrame->data());
            } else {
                std::cerr << "Unsupported color format: " << format << std::endl;
                // 尝试直接作为灰度图处理
                mat = cv::Mat(height, width, CV_8UC1, (void*)colorFrame->data());
            }
        }
    } else if(frame->type() == OB_FRAME_DEPTH) {
        auto depthFrame = std::dynamic_pointer_cast<DepthFrame>(frame);
        if(depthFrame) {
            int width = depthFrame->width();
            int height = depthFrame->height();
            
            mat = cv::Mat(height, width, CV_16UC1, (void*)depthFrame->data());
            
            // 转换为8位图像以便显示
            mat.convertTo(mat, CV_8UC1, 255.0 / 4000);
        }
    }
    
    return mat;
}