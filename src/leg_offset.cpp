#include "leg_offset.hpp"
#include "handeye_result.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace qd {
namespace {
namespace fs = std::filesystem;

/// @brief 按层检查参数路径，拒绝 YAML 中的同名重复键。
YAML::Node unique_child(const YAML::Node& parent, const std::string& key) {
    int count = 0;
    if (parent.IsMap()) {
        for (const auto& entry : parent)
            if (entry.first.as<std::string>() == key) ++count;
    }
    if (count != 1) throw std::runtime_error("轮腿参数缺失或重复 " + key);
    return parent[key];
}

/// @brief 仅接受轮腿使用的单文档 ROS 参数结构。
YAML::Node offset_node(const std::string& text) {
    const auto docs = YAML::LoadAll(text);
    if (docs.size() != 1) throw std::runtime_error("轮腿配置需为单个 YAML 文档");
    const auto params = unique_child(unique_child(docs.front(), "/**"), "ros__parameters");
    if (unique_child(params, "protocol").as<std::string>() != "infantry")
        throw std::runtime_error("目标串口协议不是 infantry");
    const auto offset = unique_child(params, "timestamp_offset");
    if (!offset.IsScalar() || !std::isfinite(offset.as<double>()))
        throw std::runtime_error("timestamp_offset 必须是有限数值");
    return offset;
}
} // namespace

LegFile LegFile::read(const std::string& path) {
    if (!fs::is_regular_file(path) || fs::is_symlink(path))
        throw std::runtime_error("未找到可写回的轮腿源配置 " + path);
    LegFile result;
    result.path = fs::canonical(path).string();
    std::ifstream file(result.path, std::ios::binary);
    std::ostringstream content;
    content << file.rdbuf();
    if (!file || !content) throw std::runtime_error("读取轮腿串口配置失败");
    result.original = content.str();
    return result;
}

LegOffset LegOffset::load(const std::string& path) {
    LegOffset result;
    static_cast<LegFile&>(result) = read(path);
    result.seconds = offset_node(result.original).as<double>();
    return result;
}

std::string LegOffset::write(double shift_ms) const {
    return commit({prepare(shift_ms)});
}

LegFile LegOffset::prepare(double shift_ms) const {
    if (!std::isfinite(shift_ms) || std::abs(shift_ms) >= 60 || std::round(shift_ms) != shift_ms)
        throw std::runtime_error("候选值不在动态标定的有效搜索范围内");
    const auto row = offset_node(original).Mark().line;
    size_t start = 0;
    for (int i = 0; i < row; ++i) {
        const auto end = original.find('\n', start);
        if (end == std::string::npos) throw std::runtime_error("无法定位 timestamp_offset");
        start = end + 1;
    }
    const auto line = original.substr(start, original.find('\n', start) - start);
    // 仅替换目标行的数字，保留缩进、注释、换行和其它参数。
    const std::regex field(
        R"(^([ \t]*timestamp_offset:[ \t]+)([-+]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][-+]?[0-9]+)?)([ \t]*(?:#.*)?\r?)$)");
    std::smatch match;
    if (!std::regex_match(line, match, field))
        throw std::runtime_error("只支持单独一行的数值型 timestamp_offset");
    std::ostringstream value;
    value.imbue(std::locale::classic());
    value << std::fixed << std::setprecision(3) << from_shift(shift_ms);
    auto updated = original;
    updated.replace(start + match.position(2), match.length(2), value.str());
    if (offset_node(updated).as<double>() != from_shift(shift_ms))
        throw std::runtime_error("轮腿参数写入前复核失败");

    return {path, original, updated};
}

std::string LegFile::commit(const std::vector<LegFile>& files) {
    const auto suffix = "." + std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    const auto verify = [](const LegFile& f) {
        if (f.updated.empty() || read(f.path).original != f.original)
            throw std::runtime_error("目标文件已改变，请重新核对 " + f.path);
    };
    for (const auto& f : files) verify(f);
    std::vector<std::string> staged;
    size_t committed = 0;
    std::string backups;
    try {
        for (const auto& f : files) {
            const auto backup = f.path + suffix + ".bak";
            const auto temp = f.path + suffix + ".tmp";
            fs::copy_file(f.path, backup);
            backups += (backups.empty() ? "" : " | ") + backup;
            fs::copy_file(backup, temp);
            staged.push_back(temp);
            std::ofstream output;
            output.exceptions(std::ios::badbit | std::ios::failbit);
            output.open(temp, std::ios::binary | std::ios::trunc);
            output << f.updated;
            output.close();
        }
        for (const auto& f : files) {
            verify(f);
            fs::rename(staged.at(committed), f.path);
            ++committed;
        }
    } catch (...) {
        std::error_code ec;
        bool failed = false;
        while (committed) {
            const auto& f = files[--committed];
            fs::copy_file(f.path + suffix + ".bak", f.path, fs::copy_options::overwrite_existing, ec);
            failed |= bool(ec);
        }
        for (const auto& temp : staged) fs::remove(temp, ec);
        if (failed) throw std::runtime_error("回滚不完整，请检查备份 " + backups);
        throw;
    }
    return backups;
}

namespace {
/// @brief 只更新单行字段，保留原文件的键名、注释及换行。
void replace_field(LegFile& file, const YAML::Node& target, const std::string& key,
                   const std::string& value) {
    size_t start = 0;
    for (int n = 0; n < target.Mark().line; ++n) {
        const auto end = file.updated.find('\n', start);
        if (end == std::string::npos) throw std::runtime_error("无法定位 " + key);
        start = end + 1;
    }
    const auto line = file.updated.substr(start, file.updated.find('\n', start) - start);
    std::smatch match;
    const std::regex field("^([ \\t]*" + key + ":[ \\t]+)([^#\\r\\n]*?)([ \\t]*(?:#.*)?\\r?)$");
    if (!std::regex_match(line, match, field) || match.length(2) == 0)
        throw std::runtime_error("目标字段应为单行 " + key);
    file.updated.replace(start + match.position(2), match.length(2), value);
}

/// @brief 校验 ROS CameraInfo 矩阵的维度和数值。
std::vector<double> matrix(const YAML::Node& root, const std::string& key, int rows, int cols) {
    const auto node = unique_child(root, key);
    const auto data = unique_child(node, "data").as<std::vector<double>>();
    if (unique_child(node, "rows").as<int>() != rows ||
        unique_child(node, "cols").as<int>() != cols ||
        data.size() != static_cast<size_t>(rows * cols))
        throw std::runtime_error("相机矩阵维度不匹配 " + key);
    for (double x : data)
        if (!std::isfinite(x)) throw std::runtime_error("相机矩阵含无效值");
    return data;
}
} // namespace

std::vector<LegFile> LegFile::geometry(const std::string& serial_path,
                                       const std::string& config_path,
                                       bool camera, bool handeye) {
    const auto serial = LegOffset::load(serial_path);
    const auto root = fs::path(serial.path).parent_path().parent_path();
    std::vector<LegFile> files;
    if (camera) {
        auto f = read((root / "camera_info.yaml").string());
        f.updated = f.original;
        const auto src = YAML::LoadFile("camera_calibration.yaml");
        const auto cfg = YAML::LoadFile(config_path);
        const auto dst = YAML::Load(f.original);
        if (unique_child(dst, "camera_name").as<std::string>() != "camera_6mm" ||
            unique_child(dst, "distortion_model").as<std::string>() != "plumb_bob" ||
            src["distortion_model"].as<std::string>() != "plumb_bob")
            throw std::runtime_error("目标应为 6 mm 主相机 plumb_bob 配置");
        for (const auto* key : {"image_width", "image_height"}) {
            if (src[key].as<int>() <= 0 || src[key].as<int>() != unique_child(dst, key).as<int>())
                throw std::runtime_error("标定分辨率与轮腿不一致，请核对相机与 ROI");
        }
        for (const std::string key : {"camera_matrix", "distortion_coefficients",
                                      "rectification_matrix", "projection_matrix"}) {
            const bool dist = key == "distortion_coefficients";
            const int cols = dist ? 5 : (key == "projection_matrix" ? 4 : 3);
            const int rows = dist ? 1 : 3;
            const auto v = dist && src[key]["rows"].as<int>() == 5
                ? matrix(src, key, 5, 1) : matrix(src, key, rows, cols);
            matrix(dst, key, rows, cols);
            if (key == "camera_matrix" && (v[0] <= 0 || v[4] <= 0 || v[8] != 1))
                throw std::runtime_error("无效的内参矩阵");
            if (dist || key == "camera_matrix") {
                const auto values = cfg[dist ? "distort_coeffs" : "camera_matrix"].as<std::vector<double>>();
                if (values != v) throw std::runtime_error("请先确认本次内参已写回标定配置");
            }
            YAML::Emitter emitter;
            emitter.SetDoublePrecision(17);
            emitter << YAML::Flow << v;
            replace_field(f, dst[key]["data"], "data", emitter.c_str());
            if (matrix(YAML::Load(f.updated), key, rows, cols) != v)
                throw std::runtime_error("无法复核轮腿相机矩阵");
        }
        files.push_back(f);
    }
    if (handeye) {
        auto f = read((root / "launch_params.yaml").string());
        f.updated = f.original;
        const auto hand = calibrate::decode_handeye_result(YAML::LoadFile("handeye_calibration.yaml"));
        auto canonical = YAML::Load(calibrate::encode_handeye_result(hand));
        const auto dst = unique_child(YAML::Load(f.original), "gimbal2camera");
        for (const auto* key : {"xyz", "rpy"}) {
            YAML::Emitter quoted;
            quoted << YAML::DoubleQuoted << canonical["gimbal2camera"][key].as<std::string>();
            replace_field(f, unique_child(dst, key), key, quoted.c_str());
            canonical["gimbal2camera"][key] = YAML::Load(f.updated)["gimbal2camera"][key].as<std::string>();
        }
        // 重新将 camera_link 外参转回光学系，与原始 R/t 对照。
        calibrate::decode_handeye_result(canonical);
        files.push_back(f);
    }
    return files;
}
} // namespace qd
