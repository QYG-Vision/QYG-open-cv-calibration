#include "hik_camera.hpp"
#include "hik_timestamp.hpp"
#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace qd::Device {

namespace {

std::string sdk_error(const char* operation, int code) {
    std::ostringstream message;
    message << operation << "失败，海康 SDK 返回 0x" << std::hex << static_cast<unsigned int>(code);
    return message.str();
}

} // namespace

Hik_Camera::Hik_Camera(const std::string& config_path): queue_(1) {
    auto version = MV_CC_GetSDKVersion();
    std::cout << "HIK SDK version: " << std::hex << version << std::dec << std::endl;

    auto yaml = YAML::LoadFile(config_path);
    exposure_time_ = yaml["HIK"]["exposure_time"].as<double>();
    if (!std::isfinite(exposure_time_) || exposure_time_ <= 0)
        throw std::invalid_argument("HIK.exposure_time 必须为有效正数（微秒）");
    // 枚举设备
    MV_CC_DEVICE_INFO_LIST device_list {};
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    if (nRet == MV_OK)
        std::cout << std::hex << "Found camera count = " << device_list.nDeviceNum << std::dec
                  << std::endl;
    // 等待设备连接
    while (device_list.nDeviceNum == 0) {
        std::cout << "No camera found!" << std::endl;
        std::cout << std::hex << "Enum state: " << nRet << std::dec << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1));
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    }

    // 打开设备，创建打开句柄
    nRet = MV_CC_CreateHandle(&camera_handle_, device_list.pDeviceInfo[0]);
    if (nRet != MV_OK)
        throw std::runtime_error(sdk_error("创建相机句柄", nRet));

    bool opened = false;
    const auto close_camera = [&opened](void* handle) {
        if (opened)
            MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
    };
    std::unique_ptr<void, decltype(close_camera)> init_handle(camera_handle_, close_camera);
    nRet = MV_CC_OpenDevice(camera_handle_);
    if (nRet != MV_OK)
        throw std::runtime_error(sdk_error("打开相机（请检查设备权限和占用情况）", nRet));
    opened = true;

    // 曝光中点计算依赖固定曝光。设备支持自动曝光时，先退出自动模式。
    MVCC_ENUMVALUE exposure_auto {};
    if (MV_CC_GetEnumValue(camera_handle_, "ExposureAuto", &exposure_auto) == MV_OK &&
        exposure_auto.nCurValue != MV_EXPOSURE_AUTO_MODE_OFF) {
        nRet = MV_CC_SetEnumValue(camera_handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
        if (nRet != MV_OK)
            throw std::runtime_error(sdk_error("关闭自动曝光 (ExposureAuto)", nRet));
    }

    nRet = MV_CC_SetFloatValue(camera_handle_, "ExposureTime", exposure_time_);
    if (nRet != MV_OK) {
        std::ostringstream message;
        message << sdk_error("设置曝光时间 (ExposureTime)", nRet)
                << "，请求值 " << exposure_time_ << " µs";
        MVCC_FLOATVALUE exposure {};
        if (MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &exposure) == MV_OK)
            message << "，设备范围 [" << exposure.fMin << ", " << exposure.fMax << "] µs";
        throw std::runtime_error(message.str());
    }
    MV_CC_SetFloatValue(camera_handle_, "Gain", yaml["HIK"]["gain"].as<double>());
    const auto adc = yaml["HIK"]["adc_bit_depth"].as<std::string>();
    if (!adc.empty() && adc != "device_default")
        MV_CC_SetEnumValueByString(camera_handle_, "ADCBitDepth", adc.c_str());
    MV_CC_SetEnumValueByString(
        camera_handle_,
        "PixelFormat",
        yaml["HIK"]["pixel_format"].as<std::string>().c_str()
    );
    const bool reverse_xy =
        yaml["HIK"]["reverse_xy"] ? yaml["HIK"]["reverse_xy"].as<bool>() : false;
    MV_CC_SetBoolValue(camera_handle_, "ReverseX", reverse_xy);
    MV_CC_SetBoolValue(camera_handle_, "ReverseY", reverse_xy);

    const bool enable_frame_rate = yaml["HIK"]["enable_frame_rate"].as<bool>();
    nRet = MV_CC_SetBoolValue(camera_handle_, "AcquisitionFrameRateEnable", enable_frame_rate);
    if (nRet != MV_OK) {
        std::cerr << sdk_error("设置帧率控制 (AcquisitionFrameRateEnable)", nRet) << std::endl;
    } else if (enable_frame_rate) {
        nRet = MV_CC_SetFloatValue(camera_handle_, "AcquisitionFrameRate", yaml["HIK"]["frame_rate"].as<double>());
        if (nRet != MV_OK)
            std::cerr << sdk_error("设置帧率 (AcquisitionFrameRate)", nRet) << std::endl;
    }

    MVCC_FLOATVALUE exposure {};
    if (MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &exposure) == MV_OK &&
        std::isfinite(exposure.fCurValue) && exposure.fCurValue > 0) {
        exposure_time_ = exposure.fCurValue;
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
    if (nRet != MV_OK)
        throw std::runtime_error(sdk_error("开始取流", nRet));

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
            const auto before = std::chrono::steady_clock::now();
            const auto wall = std::chrono::system_clock::now();
            const auto after = std::chrono::steady_clock::now();
            const auto timestamp = hik_image_time(
                raw.stFrameInfo.nHostTimeStamp, exposure_time_, wall, before, after
            );
            if (!timestamp) {
                if (!warned_bad_stamp) {
                    std::cerr << "海康主机时间戳或曝光配置无效，跳过该帧。nHostTimeStamp="
                              << raw.stFrameInfo.nHostTimeStamp << ", exposure_us="
                              << exposure_time_ << std::endl;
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

            cv::Mat dst_image;
            cv::cvtColor(img, dst_image, this->color_code_);
            img = dst_image;
            queue_.push({ img, *timestamp });

            // 将pFrame内的数据指针权限进行释放
            MV_CC_FreeImageBuffer(camera_handle_, &raw);
        }
    });
    init_handle.release();
}

Hik_Camera::~Hik_Camera() {
    running_ = false;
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
