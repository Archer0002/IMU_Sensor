#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <cmath>

class AngleMapper {
public:
    // 从CSV文件加载关节角度曲线（两列：phase, angle）
    // phase 应在 [0, 1] 范围内，且单调递增
    bool loadCurveFromFile(const std::string& filename);

    // 直接设置曲线数据（phase 和 angle 长度相同）
    void setCurve(const std::vector<double>& phases, const std::vector<double>& angles);

    // 根据归一化相位（0~1）返回线性插值后的关节角度
    double getAngle(double gait_phase_norm) const;

    // 如果曲线为空，返回默认值
    bool isValid() const { return !phases_.empty(); }

private:
    std::vector<double> phases_;   // 相位点 (0~1)
    std::vector<double> angles_;   // 对应关节角度
};
