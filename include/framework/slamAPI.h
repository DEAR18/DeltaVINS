#pragma once

#ifdef __cplusplus
extern "C" {
#endif

bool InitSlamSystem(const char* configFile);
void StartAndJoin();
void StopSystem();

void PushImageData(long long timestamp, const unsigned char* imageData, int width, int height, int channels);
void PushImuData(long long timestamp, float ax, float ay, float az, float gx, float gy, float gz);

#ifdef __cplusplus
}
#endif