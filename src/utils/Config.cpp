/**
 * This file is part of Delta_VIO.
 *
 * Delta_VIO is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Delta_VIO is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Delta_VIO. If not, see <http://www.gnu.org/licenses/>.
 */
#include "utils/Config.h"

#include <utils/utils.h>

#include <filesystem>

#include "precompile.h"

using namespace Eigen;
using namespace std;
using namespace cv;

namespace DeltaVins {
int Config::DataSourceType;
string Config::DataSourcePath;
int Config::SerialRun;
int Config::ImageStartIdx;

float Config::ExposureTime;
float Config::Gain;

string Config::CalibrationPath;
string Config::outputFileName;
string Config::ResultOutputPath;

string Config::DataSourceConfigFilePath;
int Config::CameraCalibration;
int Config::NoDebugOutput;
int Config::NoResultOutput;
int Config::NoGUI;
int Config::MaxRunFPS;
int Config::RecordData;
int Config::RecordIMU;
int Config::RecordImage;
int Config::UploadImage;
int Config::RunVIO;
int Config::PlaneConstraint;
ResultOutputFormat Config::OutputFormat;
string Config::VisualizerServerIP;
int Config::MaxNumToTrack;
int Config::MaskSize;
bool Config::UseGnss;
bool Config::UseStereo;
bool Config::UseOdometer;
bool Config::UseBackTracking;
int Config::FastScoreThreshold;

bool Config::loadConfigFile(const std::string& configFile) {
    _clear();

    FileStorage config_file_cv, data_source_config_file_cv,
        camera_calib_file_cv;
    // get current path
    std::filesystem::path currentPath = std::filesystem::current_path();

    config_file_cv.open(configFile, FileStorage::READ);
    if (!config_file_cv.isOpened()) {
        throw std::runtime_error("fail to open config file at " + configFile);
    } else {
        LOGI("Load config :%s", configFile.c_str());
    }

    config_file_cv["DataSourceConfigFilePath"] >> DataSourceConfigFilePath;
    if (DataSourceConfigFilePath.empty()) {
        LOGE("DataSourceConfigFilePath in %s is empty !", configFile.c_str());
        return false;
    }

    data_source_config_file_cv.open(DataSourceConfigFilePath,
                                    FileStorage::READ);
    if (!data_source_config_file_cv.isOpened()) {
        throw std::runtime_error("fail to open data source config file at " +
                                 DataSourceConfigFilePath);
    } else {
        LOGI("Load data source config :%s", DataSourceConfigFilePath.c_str());
    }
    config_file_cv["CalibrationPath"] >> CalibrationPath;
    if (CalibrationPath.empty()) {
        LOGE("CalibrationPath in %s is empty !", configFile.c_str());
        return false;
    }
    config_file_cv["PlaneConstraint"] >> PlaneConstraint;

    string temp;
    PlaneConstraint = false;
    data_source_config_file_cv["DataSourceType"] >> temp;
    if (temp == "EUROC" || temp == "Euroc")
        DataSourceType = DataSrcEuroc;
    else if (temp == "Synthetic")
        DataSourceType = DataSrcSynthetic;
    else if (temp == "Android")
        DataSourceType = DataSrcAndroid;
    else
        throw std::runtime_error("Unknown DataSource:" + temp);

    data_source_config_file_cv["DataSourcePath"] >> DataSourcePath;

    // GyroNoise2 = GyroNoise2 * (GyroNoise2 * nImuSample);
    // AccNoise2 = AccNoise2 * (AccNoise2 * nImuSample);
    // GyroBiasNoise2 = GyroBiasNoise2 * (GyroBiasNoise2 * nImuSample);
    // AccBiasNoise2 = AccBiasNoise2 * (AccBiasNoise2 * nImuSample);
    // ImageNoise2 = ImageNoise2 * ImageNoise2;

    data_source_config_file_cv["ImageStartIdx"] >> ImageStartIdx;
    config_file_cv["SerialRun"] >> SerialRun;
    config_file_cv["NoGUI"] >> NoGUI;
    config_file_cv["NoDebugOutput"] >> NoDebugOutput;
    config_file_cv["MaxRunFPS"] >> MaxRunFPS;
    config_file_cv["RecordImu"] >> RecordIMU;
    config_file_cv["RecordImage"] >> RecordImage;
    config_file_cv["NoResultOutput"] >> NoResultOutput;
    config_file_cv["ExposureTime"] >> ExposureTime;
    config_file_cv["Gain"] >> Gain;
    config_file_cv["CameraCalibration"] >> CameraCalibration;
    config_file_cv["VisualizerServerIP"] >> VisualizerServerIP;
    config_file_cv["UploadImage"] >> UploadImage;
    config_file_cv["RunVIO"] >> RunVIO;
    config_file_cv["ResultOutputPath"] >> ResultOutputPath;
    config_file_cv["ResultOutputName"] >> outputFileName;
    config_file_cv["MaxNumToTrack"] >> MaxNumToTrack;
    config_file_cv["MaskSize"] >> MaskSize;
    config_file_cv["UseGnss"] >> UseGnss;
    config_file_cv["UseStereo"] >> UseStereo;
    config_file_cv["UseOdometer"] >> UseOdometer;
    config_file_cv["UseBackTracking"] >> UseBackTracking;
    config_file_cv["FastScoreThreshold"] >> FastScoreThreshold;

    if (RecordImage || RecordIMU) RecordData = 1;

    if (ResultOutputPath.empty()) {
        ResultOutputPath = "./TestResults/";
    }

    existOrMkdir(ResultOutputPath);
    if (outputFileName.empty()) {
        outputFileName = "outputPose";
    }
    outputFileName = ResultOutputPath + outputFileName;

    config_file_cv["ResultOutputFormat"] >> temp;
    if (temp == "TUM") {
        OutputFormat = ResultOutputFormat::TUM;
        outputFileName += ".tum";
    } else if (temp == "KITTI") {
        OutputFormat = ResultOutputFormat::KITTI;
        outputFileName += ".kitti";
    } else if (temp == "EUROC") {
        OutputFormat = ResultOutputFormat::EUROC;
        outputFileName += ".euroc";
    } else {
        throw std::runtime_error("Unknown ResultOutputFormat: " + temp);
    }

    return true;
}

void Config::_clear() {
    RecordData = 0;
    RecordIMU = 0;
    RecordImage = 0;
    NoResultOutput = 0;
    ExposureTime = 0.01f;
    Gain = 1.0f;
    CameraCalibration = 0;
    UploadImage = 0;
    RunVIO = 0;
    PlaneConstraint = 0;
}

#if 0
    void Config::generateTemplateFile()
	{
		cv::FileStorage configFile("Config/Config.yaml",FileStorage::WRITE);
		configFile.write("PixelNoise",2.);
		configFile.write("GyroNoise",2.);
		configFile.write("AccNoise",2.);
		configFile.write("GyroBiasNoise",2.);
		configFile.write("AccBiasNoise",2.);
		configFile.write("ImageStartIdx",2);
		configFile.write("SerialRun",1);
		configFile.write("CameraCalibrationPath","path");
		configFile.write("ImuSampleFps","400");
		configFile.write("DatasetPath","Path");
		configFile.write("DatasetType","Type");

	}
#endif

}  // namespace DeltaVins
