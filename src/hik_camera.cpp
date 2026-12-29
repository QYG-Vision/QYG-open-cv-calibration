#include "hik_camera.hpp"
#include "hik_timestamp.hpp"
#include <cmath>
#include <opencv2/highgui.hpp>
#include <stdexcept>
#include <string>

namespace qd::Device {

Hik_Camera::Hik_Camera(const std::string& config_path): queue_(1) {
    auto version = MV_CC_GetSDKVersion();
    std::cout << "HIK SDK version: " << std::hex << version << std::dec << std::endl;

    auto yaml = YAML::LoadFile(config_path);
    const double requested_us = yaml["HIK"]["exposure_time"].as<double>();
    if (!std::isfinite(requested_us) || requested_us <= 0.0) {
        throw std::invalid_argument("HIK.exposure_time 必须为正的微秒数");
    }
    // 枚举设备
    MV_CC_DEVICE_INFO_LIST device_list;
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    if (nRet == MV_OK)
        std::cout << std::hex << "Found camera count = " << device_list.nDeviceNum << std::dec
                  << std::endl;
    // 等待设备连接
    while (device_list.nDeviceNum == 0) {
        std::cout << "No camera found!" << std::endl;
        std::cout << std::hex << "Enum state: " << nRet << std::dec << std::endl;
        cv::waitKey(1000);
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    }

    // 打开设备，创建打开句柄
    MV_CC_CreateHandle(&camera_handle_, device_list.pDeviceInfo[0]);
    nRet = MV_CC_OpenDevice(camera_handle_);

    // 配置参数
    MV_CC_SetBoolValue(
        camera_handle_,
        "AcquisitionFrameRateEnable",
        yaml["HIK"]["enable_frame_rate"].as<bool>()
    );
    MV_CC_SetFloatValue(
        camera_handle_,
        "AcquisitionFrameRate",
        yaml["HIK"]["frame_rate"].as<double>()
    );
    MV_CC_SetFloatValue(camera_handle_, "Gain", yaml["HIK"]["gain"].as<double>());
    MV_CC_SetEnumValueByString(
        camera_handle_,
        "ADCBitDepth",
        yaml["HIK"]["adc_bit_depth"].as<std::string>().c_str()
    );
    MV_CC_SetEnumValueByString(
        camera_handle_,
        "PixelFormat",
        yaml["HIK"]["pixel_format"].as<std::string>().c_str()
    );

    // 与实车相同。帧内无曝光信息时，仅允许使用已确认的手动曝光回读值。
    MVCC_ENUMVALUE mode {};
    const bool fixed = MV_CC_GetEnumValue(camera_handle_, "ExposureAuto", &mode) == MV_OK
        && mode.nCurValue == MV_EXPOSURE_AUTO_MODE_OFF;
    const int manual = fixed
        ? MV_OK
        : MV_CC_SetEnumValueByString(camera_handle_, "ExposureAuto", "Off");
    const int write = manual == MV_OK
        ? MV_CC_SetFloatValue(camera_handle_, "ExposureTime", static_cast<float>(requested_us))
        : manual;
    MVCC_FLOATVALUE exposure {};
    const auto read = MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &exposure);
    const bool verified = manual == MV_OK && read == MV_OK && std::isfinite(exposure.fCurValue)
        && exposure.fCurValue > 0.0f;
    exposure_time_ = verified ? exposure.fCurValue : 0.0;
    if (write != MV_OK || !verified || std::abs(exposure.fCurValue - requested_us) > 1.0) {
        std::cerr << "海康曝光请求 " << requested_us << " µs，回读 " << exposure.fCurValue
                  << " µs，手动模式、写入、读取返回码 " << manual << ", " << write << ", "
                  << read << std::endl;
    }

    // 获得图像格式
    auto pixel_type = yaml["HIK"]["pixel_format"].as<std::string>();
    const static std::unordered_map<std::string, cv::ColorConversionCodes> type_map = {
        { "BayerGR8", cv::COLOR_BayerGR2RGB },
        { "BayerRG8", cv::COLOR_BayerRG2RGB },
        { "BayerGB8", cv::COLOR_BayerGB2RGB },
        { "BayerBG8", cv::COLOR_BayerBG2RGB }
    };
    this->color_code_ = type_map.at(pixel_type);

    // 开始采集图像
    nRet = MV_CC_StartGrabbing(camera_handle_);
    if (nRet != MV_OK) {
        std::cout << "MV_CC_StartGrabbing failed: " << nRet << std::endl;
    }

    daemon_thread_ = std::thread([this]() {
        bool warned_bad_stamp = false;
        while (running_) {
            MV_FRAME_OUT raw {};
            nRet = MV_CC_GetImageBuffer(camera_handle_, &raw, 1000);
            if (nRet != MV_OK) {
                std::cout << std::hex << "No image data: " << nRet << std::dec << std::endl;
                continue;
            }
            if (!running_) {
                MV_CC_FreeImageBuffer(camera_handle_, &raw);
                break;
            }
            // 帧的时间来源只有 SDK 主机戳。相邻的时钟读数用于映射到姿态时间轴。
            const auto host_ms = raw.stFrameInfo.nHostTimeStamp;
            const auto before = std::chrono::steady_clock::now();
            const auto wall = std::chrono::system_clock::now();
            const auto after = std::chrono::steady_clock::now();
            const double frame_us = raw.stFrameInfo.fExposureTime;
            const double exposure_us =
                std::isfinite(frame_us) && frame_us > 0.0 ? frame_us : exposure_time_;
            const auto timestamp = hik_image_time(host_ms, exposure_us, wall, before, after);
            if (!timestamp) {
                if (!warned_bad_stamp) {
                    std::cerr << "海康主机时间戳或曝光配置无效，跳过该帧。nHostTimeStamp="
                              << host_ms << ", exposure_us=" << exposure_us << std::endl;
                    warned_bad_stamp = true;
                }
                MV_CC_FreeImageBuffer(camera_handle_, &raw);
                // 让工作台仍能处理停止请求，避免以应用取帧时刻代替无效的 SDK 时间戳。
                queue_.push(CameraData {});
                continue;
            }
            warned_bad_stamp = false;
            cv::Mat img(
                cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight),
                CV_8U,
                raw.pBufAddr
            );

            // unsigned char *pDataForRGB = (unsigned char*)malloc(raw.stFrameInfo.nExtendWidth *
            // raw.stFrameInfo.nExtendHeight * 4 + 2048);
            MV_CC_PIXEL_CONVERT_PARAM cvt_param;
            cvt_param.nWidth = raw.stFrameInfo.nWidth;
            cvt_param.nHeight = raw.stFrameInfo.nHeight;

            cvt_param.pSrcData = raw.pBufAddr;
            cvt_param.nSrcDataLen = raw.stFrameInfo.nFrameLen;
            cvt_param.enSrcPixelType = raw.stFrameInfo.enPixelType;

            cvt_param.pDstBuffer = img.data;
            // cvt_param.pDstBuffer = pDataForRGB;
            cvt_param.nDstBufferSize =
                raw.stFrameInfo.nExtendWidth * raw.stFrameInfo.nExtendHeight * 4 + 2048;
            cvt_param.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
            // nRet = MV_CC_ConvertPixelType(camera_handle_, &cvt_param);
            // cv::Mat dst_image(
            //     cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight),
            //     CV_8UC3,
            //     pDataForRGB
            // );
            cv::Mat dst_image;
            cv::cvtColor(img, dst_image, this->color_code_);
            img = dst_image;
            queue_.push({ img, *timestamp });

            // 将pFrame内的数据指针权限进行释放
            MV_CC_FreeImageBuffer(camera_handle_, &raw);
        }
    });
}

Hik_Camera::~Hik_Camera() {
    running_ = false;
    // 等取帧线程归还最后一个 SDK 缓冲区，再关闭和销毁相机句柄。
    if (daemon_thread_.joinable())
        daemon_thread_.join();
    if (camera_handle_) {
        MV_CC_StopGrabbing(camera_handle_);
        MV_CC_CloseDevice(camera_handle_);
        MV_CC_DestroyHandle(camera_handle_);
    }
}

cv::Mat Hik_Camera::get_image() {
    CameraData data;
    queue_.pop(data);
    return data.img;
}

void Hik_Camera::read(cv::Mat& img, std::chrono::steady_clock::time_point& timestamp) {
    CameraData data;
    queue_.pop(data);

    img = data.img;
    timestamp = data.timestamp;
}

} // namespace qd::Device
