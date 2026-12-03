#ifndef ORBBEC_INITIALIZER_H
#define ORBBEC_INITIALIZER_H

#include <libobsensor/ObSensor.hpp>
#include <memory>

using namespace ob;

class OrbbecInitializer {
private:
    std::shared_ptr<Context> context;
    std::shared_ptr<Device> device;
    std::shared_ptr<Pipeline> pipeline;
    std::shared_ptr<Config> config;

public:
    OrbbecInitializer();
    ~OrbbecInitializer();
    std::shared_ptr<Pipeline> getPipeline();
    std::shared_ptr<Config> getConfig();
    bool startPipeline();
};

#endif // ORBBEC_INITIALIZER_H