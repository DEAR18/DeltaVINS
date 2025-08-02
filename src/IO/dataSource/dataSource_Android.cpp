#include "IO/dataSource/dataSource_Android.h"

#include <opencv2/opencv.hpp>
#include "dataStructure/sensorStructure.h"
#include "utils/log.h"

namespace DeltaVins {

void DataSource_Android::StartReceive() { is_running_ = true; }

void DataSource_Android::StopReceive() { is_running_ = false; }

void DataSource_Android::PushImageData(int64_t timestamp,
                                       const uint8_t* imageData, int width,
                                       int height, int channels) {
    if (!is_running_) {
        return;
    }

    cv::Mat image;
    if (channels == 1) {
        image = cv::Mat(height, width, CV_8UC1, const_cast<uint8_t*>(imageData))
                    .clone();
    } else if (channels == 3) {
        image = cv::Mat(height, width, CV_8UC3, const_cast<uint8_t*>(imageData))
                    .clone();
        cv::cvtColor(image, image, cv::COLOR_BGR2GRAY);
    } else {
        LOGE("Unsupported image channels: %d", channels);
        return;
    }

    auto imageDataPtr = std::make_shared<ImageData>();
    imageDataPtr->timestamp = timestamp;
    imageDataPtr->image = image;

    std::lock_guard<std::mutex> lck(mtx_image_observer_);
    for (auto observer : image_observers_) {
        observer->OnImageReceived(imageDataPtr);
    }
}

void DataSource_Android::PushImuData(int64_t timestamp, float ax, float ay,
                                     float az, float gx, float gy, float gz) {
    if (!is_running_) {
        return;
    }

    ImuData imuData;
    imuData.timestamp = timestamp;
    imuData.acc = Vector3f(ax, ay, az);
    imuData.gyro = Vector3f(gx, gy, gz);

    std::lock_guard<std::mutex> lck(mtx_imu_observer_);
    for (auto observer : imu_observers_) {
        observer->OnImuReceived(imuData);
    }
}

}  // namespace DeltaVins
