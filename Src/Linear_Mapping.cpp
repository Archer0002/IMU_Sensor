#include "Linear_Mapping.h"

bool AngleMapper::loadCurveFromFile(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "无法打开关节曲线文件: " << filename << std::endl;
        return false;
    }

    phases_.clear();
    angles_.clear();
    std::string line;
    bool isFirstLine = true;
    while (std::getline(file, line)) {
        if (line.empty()) continue;
        // 跳过可能的表头
        if (isFirstLine && (line.find("phase") != std::string::npos || line.find("Phase") != std::string::npos)) {
            isFirstLine = false;
            continue;
        }
        isFirstLine = false;
        std::stringstream ss(line);
        std::string token;
        double phase, angle;
        if (std::getline(ss, token, ',')) phase = std::stod(token);
        else continue;
        if (std::getline(ss, token, ',')) angle = std::stod(token);
        else continue;
        phases_.push_back(phase);
        angles_.push_back(angle);
    }
    file.close();

    if (phases_.empty()) {
        std::cerr << "曲线文件无有效数据" << std::endl;
        return false;
    }

    // 确保相位单调递增
    for (size_t i = 1; i < phases_.size(); ++i) {
        if (phases_[i] < phases_[i - 1]) {
            std::cerr << "相位数据必须单调递增" << std::endl;
            return false;
        }
    }
    return true;
}

void AngleMapper::setCurve(const std::vector<double>& phases, const std::vector<double>& angles) {
    phases_ = phases;
    angles_ = angles;
}

double AngleMapper::getAngle(double gait_phase_norm) const {
    if (phases_.empty()) return 0.0;

    // 处理边界情况
    if (gait_phase_norm <= phases_.front()) return angles_.front();
    if (gait_phase_norm >= phases_.back()) return angles_.back();

    // 二分查找插值区间
    auto it = std::upper_bound(phases_.begin(), phases_.end(), gait_phase_norm);
    size_t idx = it - phases_.begin();
    if (idx == 0) return angles_.front();
    if (idx >= phases_.size()) return angles_.back();

    double p0 = phases_[idx - 1], p1 = phases_[idx];
    double a0 = angles_[idx - 1], a1 = angles_[idx];
    double t = (gait_phase_norm - p0) / (p1 - p0);
    return a0 + t * (a1 - a0);
}