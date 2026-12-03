#include "image_processor.h"

ImageProcessor::ImageProcessor() {
    // 优化参数，提高圆环检测能力
    blurSize = 7;
    cannyThreshold1 = 50;
    cannyThreshold2 = 150;
    houghDp = 1.1;
    houghMinDist = 60;
    houghParam1 = 80;
    houghParam2 = 20;  // 进一步降低阈值，提高检测率
    houghMinRadius = 10;
    houghMaxRadius = 200;  // 进一步增加最大半径，适应更大的圆环
}

ImageProcessor::~ImageProcessor() {
}

void ImageProcessor::setParams(int blurSize, int cannyThreshold1, int cannyThreshold2, 
                               double houghDp, double houghMinDist, double houghParam1, 
                               double houghParam2, int houghMinRadius, int houghMaxRadius) {
    this->blurSize = blurSize;
    this->cannyThreshold1 = cannyThreshold1;
    this->cannyThreshold2 = cannyThreshold2;
    this->houghDp = houghDp;
    this->houghMinDist = houghMinDist;
    this->houghParam1 = houghParam1;
    this->houghParam2 = houghParam2;
    this->houghMinRadius = houghMinRadius;
    this->houghMaxRadius = houghMaxRadius;
}

cv::Mat ImageProcessor::preprocessImage(const cv::Mat &input) {
    cv::Mat gray, blurred, edges;
    
    // 检查输入图像是否为空
    if(input.empty()) {
        std::cerr << "Input image is empty!" << std::endl;
        return edges;
    }
    
    // 检查输入图像的通道数
    if(input.channels() == 3) {
        // 如果是彩色图，转换为灰度图
        cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
    } else if(input.channels() == 1) {
        // 如果已经是灰度图，直接使用
        gray = input.clone();
    } else {
        // 其他通道数，尝试转换为灰度图
        std::cerr << "Input image has " << input.channels() << " channels, converting to gray..." << std::endl;
        cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
    }
    
    // 直方图均衡化，提高对比度
    cv::equalizeHist(gray, gray);
    
    // 高斯模糊，去除噪声
    cv::GaussianBlur(gray, blurred, cv::Size(blurSize, blurSize), 0);
    
    // 边缘检测
    cv::Canny(blurred, edges, cannyThreshold1, cannyThreshold2);
    
    // 形态学操作，增强边缘
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(edges, edges, cv::MORPH_DILATE, kernel);
    
    return edges;
}

std::vector<cv::Vec3f> ImageProcessor::detectBlackCircles(const cv::Mat &input) {
    std::vector<cv::Vec3f> circles;
    
    try {
        // 检查输入图像是否为空
        if(input.empty()) {
            std::cerr << "Input image is empty!" << std::endl;
            return circles;
        }
        
        // 输出输入图像信息
        std::cout << "Input image size: " << input.cols << "x" << input.rows << std::endl;
        
        // 预处理图像
        cv::Mat processed = preprocessImage(input);
        
        // 输出处理后图像信息
        std::cout << "Processed image size: " << processed.cols << "x" << processed.rows << std::endl;
        
        // 霍夫圆检测
        cv::HoughCircles(processed, circles, cv::HOUGH_GRADIENT, 
                        houghDp, houghMinDist, houghParam1, houghParam2, 
                        houghMinRadius, houghMaxRadius);
        
        // 输出原始检测结果数量
        std::cout << "Raw circles detected: " << circles.size() << std::endl;
        
        // 接受任意颜色的圆环
        std::vector<cv::Vec3f> detectedCircles;
        for(size_t i = 0; i < circles.size(); i++) {
            cv::Vec3f circle = circles[i];
            int x = cvRound(circle[0]);
            int y = cvRound(circle[1]);
            int r = cvRound(circle[2]);
            
            // 检查圆心是否在图像范围内
            if(x >= 0 && x < input.cols && y >= 0 && y < input.rows) {
                // 直接添加所有检测到的圆环
                detectedCircles.push_back(circle);
                std::cout << "  Circle " << i+1 << ": X=" << x << ", Y=" << y << ", Radius=" << r << std::endl;
            }
        }
        
        // 输出检测结果数量
        std::cout << "Final circles detected: " << detectedCircles.size() << std::endl;
        
        return detectedCircles;
    } catch(cv::Exception &e) {
        std::cerr << "Detect circles error: " << e.what() << std::endl;
        return circles;
    }
}

cv::Mat ImageProcessor::drawCircles(const cv::Mat &input, const std::vector<cv::Vec3f> &circles) {
    cv::Mat output;
    
    // 检查输入图像是否为空
    if(input.empty()) {
        std::cerr << "Input image is empty!" << std::endl;
        return output;
    }
    
    // 如果输入是灰度图，转换为彩色图
    if(input.channels() == 1) {
        cv::cvtColor(input, output, cv::COLOR_GRAY2BGR);
    } else {
        output = input.clone();
    }
    
    for(size_t i = 0; i < circles.size(); i++) {
        cv::Vec3f circle = circles[i];
        int x = cvRound(circle[0]);
        int y = cvRound(circle[1]);
        int r = cvRound(circle[2]);
        
        // 绘制圆，使用更粗的线条和更醒目的颜色
        cv::circle(output, cv::Point(x, y), r, cv::Scalar(0, 255, 0), 3);
        
        // 绘制圆心，使用更醒目的颜色
        cv::circle(output, cv::Point(x, y), 4, cv::Scalar(0, 0, 255), -1);
        
        // 绘制坐标文本，使用更大的字体和更醒目的颜色
        std::string text = "(" + std::to_string(x) + ", " + std::to_string(y) + ") r=" + std::to_string(r);
        cv::putText(output, text, cv::Point(x - 70, y - 15), 
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
    }
    
    // 如果检测到圆环，添加检测成功的文本
    if(!circles.empty()) {
        cv::putText(output, "Circle detected!", cv::Point(20, 30), 
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
    } else {
        // 如果没有检测到圆环，添加提示文本
        cv::putText(output, "No circle detected", cv::Point(20, 30), 
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
    }
    
    return output;
}