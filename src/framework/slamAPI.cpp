#include "framework/slamAPI.h"

#include "Algorithm/vision/camModel/camModel.h"
#include "IO/dataBuffer/imuBuffer.h"
#include "IO/dataSource/dataSource.h"
#include "IO/dataSource/dataSource_Euroc.h"
#include "IO/dataSource/dataSource_Android.h"
#include "framework/VIOModule.h"
#include "precompile.h"
#include "utils/Config.h"
#include "utils/log.h"

#include "IO/dataOuput/DataRecorder.h"
#include "IO/dataSource/dataSource_Synthetic.h"
#include "utils/TickTock.h"

#include "IO/dataBuffer/GnssBuffer.h"
#include "IO/dataBuffer/OdometerBuffer.h"
#include "utils/SensorConfig.h"

using namespace DeltaVins;

DataSource::Ptr dataSourcePtr = nullptr;
VIOModule::Ptr vioModulePtr = nullptr;
DataRecorder::Ptr dataRecorderPtr = nullptr;

bool InitSlamSystem(const char* configFile) {
    // Init Log
    logInit();

    // load config file
    if (!Config::loadConfigFile(configFile)) {
        return false;
    }
    if (!SensorConfig::Instance().LoadConfig(Config::CalibrationPath)) {
        return false;
    }
    // CamModel::loadCalibrations();
    if (Config::CameraCalibration) {
        return true;
    }

    // Init DataSource
    if (Config::DataSourceType == DataSrcEuroc)
        dataSourcePtr = std::static_pointer_cast<DataSource>(
            std::make_shared<DataSource_Euroc>());
    else if (Config::DataSourceType == DataSrcSynthetic)
        dataSourcePtr = std::static_pointer_cast<DataSource>(
            std::make_shared<DataSource_Synthetic>());
    else if (Config::DataSourceType == DataSrcAndroid)
        dataSourcePtr = std::static_pointer_cast<DataSource>(
            std::make_shared<DataSource_Android>());
    else
        LOGE("Unknown DataSourceType");

    // Init VIO Module

    if (Config::RunVIO) vioModulePtr = std::make_shared<VIOModule>();

    if (Config::RecordData) {
        dataRecorderPtr = std::make_shared<DataRecorder>();
        dataSourcePtr->AddImageObserver(dataRecorderPtr.get());
    }

    // add links between modules
    if (Config::RunVIO) dataSourcePtr->AddImageObserver(vioModulePtr.get());
    dataSourcePtr->AddImuObserver(&ImuBuffer::Instance());
    if (Config::UseGnss) {
        dataSourcePtr->AddNavSatFixObserver(&GnssBuffer::Instance());
    }
    if (Config::UseOdometer) {
        dataSourcePtr->AddOdometerObserver(&OdometerBuffer::Instance());
    }

    return true;
}

void StartAndJoin() {
    if (Config::CameraCalibration) return;

    // Start all modules
    if (Config::RunVIO) {
        LOGI("Start VIO");
        vioModulePtr->Start();
    }
    if (Config::RecordData) {
        LOGI("Start Record Data\"");
        dataRecorderPtr->Start();
    }

    auto dataSourceAndroidPtr =
        std::dynamic_pointer_cast<DataSource_Android>(dataSourcePtr);
    if (dataSourceAndroidPtr) {
        dataSourceAndroidPtr->StartReceive();
    }

    // Join
    vioModulePtr->Join();
}

void StopSystem() {
    if (Config::CameraCalibration) return;
    TickTock::outputResult(Config::ResultOutputPath + "/Time.txt");
    auto dataSourceAndroidPtr =
        std::dynamic_pointer_cast<DataSource_Android>(dataSourcePtr);
    if (dataSourceAndroidPtr) {
        dataSourceAndroidPtr->StopReceive();
    }
    if (Config::RunVIO) vioModulePtr->Stop();
    finishLogging();
}

void PushImageData(long long timestamp, const unsigned char* imageData,
                   int width, int height, int channels) {
    auto dataSourceAndroidPtr =
        std::dynamic_pointer_cast<DataSource_Android>(dataSourcePtr);
    if (dataSourceAndroidPtr) {
        dataSourceAndroidPtr->PushImageData(timestamp, imageData, width, height,
                                            channels);
    } else {
        LOGE("AndroidDataSource not initialized");
    }
}

void PushImuData(long long timestamp, float ax, float ay, float az, float gx,
                 float gy, float gz) {
    auto dataSourceAndroidPtr =
        std::dynamic_pointer_cast<DataSource_Android>(dataSourcePtr);
    if (dataSourceAndroidPtr) {
        dataSourceAndroidPtr->PushImuData(timestamp, ax, ay, az, gx, gy, gz);
    } else {
        LOGE("AndroidDataSource not initialized");
    }
}