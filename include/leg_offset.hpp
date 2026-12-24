#pragma once

#include <string>
#include <vector>

namespace qd {

/// @brief 只修改工作台预览过的轮腿文件，提交前再次检查磁盘内容。
struct LegFile {
    std::string path;
    std::string original;
    std::string updated;

    /// @brief 读取普通文件快照，拒绝符号链接。
    static LegFile read(const std::string& path);

    /// @brief 从当前相机与手眼标定结果生成主相机配置预览。
    /// @param serial_path 轮腿串口配置路径，据此定位同工程的相机和启动配置。
    /// @param config_path 当前工作台配置，用来核对已确认的相机矩阵。
    /// @param camera 是否写入主相机内参。
    /// @param handeye 是否写入主相机外参。
    /// @return 仅包含选定目标的写入计划。
    static std::vector<LegFile> geometry(const std::string& serial_path,
                                         const std::string& config_path,
                                         bool camera, bool handeye);

    /// @brief 先备份并暂存全部文件，失败时回滚已替换的文件。
    /// @return 备份路径列表。
    static std::string commit(const std::vector<LegFile>& files);
};

/// @brief 验证时读取的轮腿配置快照，仅允许替换指定偏移量。
struct LegOffset : LegFile {
    double seconds = 0;

    /// @brief 读取并检查轮腿 infantry 串口参数，拒绝重复或缺失的键。
    /// @param path 工作台启动时指定的串口 YAML 路径。
    /// @return 原文件快照及当前姿态时间戳偏移（秒）。
    static LegOffset load(const std::string& path);

    /// @brief 检查快照后备份并原子替换轮腿配置，不接受外部传入的目标路径。
    /// @param shift_ms 通过独立验证的图像查询偏移，毫秒。
    /// @return 原文件备份的路径，失败抛出异常。
    std::string write(double shift_ms) const;

    /// @brief 生成仅替换时间偏移的计划，参数为图像查询偏移（毫秒）。
    LegFile prepare(double shift_ms) const;

    /// @brief 将图像查询偏移（毫秒）转换成轮腿姿态打戳偏移。
    /// @return 可直接赋给 timestamp_offset 的有符号秒数，直接覆盖旧值。
    static double from_shift(double shift_ms) {
        return shift_ms == 0 ? 0.0 : -shift_ms / 1000.0;
    }
};

} // namespace qd
