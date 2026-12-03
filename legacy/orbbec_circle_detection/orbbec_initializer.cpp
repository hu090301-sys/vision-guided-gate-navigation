#include <iostream>
#include "orbbec_initializer.h"

OrbbecInitializer::OrbbecInitializer() {
    try {
        // 初始化SDK
        context = std::make_shared<Context>();
        
        // 枚举设备
        auto deviceList = context->queryDeviceList();
        if(deviceList->deviceCount() == 0) {
            std::cerr << "No device found!" << std::endl;
            throw std::runtime_error("No device found!");
        }
        
        // 打开第一个设备
        device = deviceList->getDevice(0);
        std::cout << "Device found!" << std::endl;
        
        // 创建管道
        pipeline = std::make_shared<Pipeline>(device);
        
        // 配置流
        config = std::make_shared<Config>();
        
        // 配置彩色流
        auto colorProfiles = pipeline->getStreamProfileList(OB_SENSOR_COLOR);
        if(colorProfiles) {
            auto colorProfile = colorProfiles->getProfile(0);
            config->enableStream(colorProfile);
        }
        
        // 配置深度流
        auto depthProfiles = pipeline->getStreamProfileList(OB_SENSOR_DEPTH);
        if(depthProfiles) {
            auto depthProfile = depthProfiles->getProfile(0);
            config->enableStream(depthProfile);
        }
        
    } catch(Error &e) {
        std::cerr << "Initialize error: " << e.getMessage() << std::endl;
        throw std::runtime_error(std::string("Initialize error: ") + e.getMessage());
    }
}

OrbbecInitializer::~OrbbecInitializer() {
    try {
        // 停止管道
        if(pipeline) {
            pipeline->stop();
        }
    } catch(Error &e) {
        std::cerr << "Stop pipeline error: " << e.getMessage() << std::endl;
    }
}

std::shared_ptr<Pipeline> OrbbecInitializer::getPipeline() {
    return pipeline;
}

std::shared_ptr<Config> OrbbecInitializer::getConfig() {
    return config;
}

bool OrbbecInitializer::startPipeline() {
    try {
        if(pipeline && config) {
            pipeline->start(config);
            std::cout << "Pipeline started successfully!" << std::endl;
            return true;
        }
        return false;
    } catch(Error &e) {
        std::cerr << "Start pipeline error: " << e.getMessage() << std::endl;
        return false;
    }
}