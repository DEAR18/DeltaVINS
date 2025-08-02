#pragma once
#include <string>
#include <vector>

namespace DeltaVins {
enum DataSrcType { DataSrcEuroc, DataSrcSynthetic, DataSrcAndroid };

enum class ResultOutputFormat {
    TUM,
    KITTI,
    EUROC,
};

struct Config {
    static bool loadConfigFile(const std::string& configFile);

    static int DataSourceType;
    static std::string DataSourcePath;
    static int ImageStartIdx;
    static std::string CalibrationPath;
    static int SerialRun;
    static int NoGUI;
    static int NoDebugOutput;
    static int NoResultOutput;
    static int MaxRunFPS;
    static std::string outputFileName;
    static std::string ResultOutputPath;
    static int CameraCalibration;
    static int RecordData;
    static int RunVIO;
    static int RecordIMU;
    static int RecordImage;
    static float ExposureTime;
    static float Gain;
    static int PlaneConstraint;
    static std::string DataSourceConfigFilePath;
    static ResultOutputFormat OutputFormat;
    static void _clear();
    static int MaxNumToTrack;
    static int MaskSize;
    static int FastScoreThreshold;

    static std::string VisualizerServerIP;
    static int UploadImage;

    static bool UseGnss;
    static bool UseStereo;
    static bool UseOdometer;
    static bool UseBackTracking;
};
}  // namespace DeltaVins
