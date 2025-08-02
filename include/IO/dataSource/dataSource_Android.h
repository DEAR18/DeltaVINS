#pragma once

#include "dataSource.h"

namespace DeltaVins {

class DataSource_Android : public DataSource {
   public:
    DataSource_Android() = default;
    ~DataSource_Android() = default;

    using Ptr = std::shared_ptr<DataSource_Android>;

    void PushImageData(int64_t timestamp, const uint8_t* imageData, int width,
                       int height, int channels);

    void PushImuData(int64_t timestamp, float ax, float ay, float az, float gx,
                     float gy, float gz);

    void StartReceive();

    void StopReceive();

   private:
    bool HaveThingsTodo() override { return false; };
    void DoWhatYouNeedToDo() override { return; };

   private:
    bool is_running_ = false;
};

}  // namespace DeltaVins
