#include "DeviceModel.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <cstdint>

using namespace std;

// 构造函数
DeviceModel::DeviceModel(const string& deviceName, CallbackFunction callback)
    : deviceName(deviceName), callback_method(callback), isOpen(false) {
    cout << "Initialize device model: " << deviceName << endl;
}

// 设置字符串数据
void DeviceModel::set(const string& key, const string& value) {
    deviceData[key] = value;
}

// 设置浮点数数据
void DeviceModel::set(const string& key, float value) {
    deviceData[key] = to_string(value);
}

// 设置整数数据
void DeviceModel::set(const string& key, int value) {
    deviceData[key] = to_string(value);
}

// 获取字符串数据
string DeviceModel::getString(const string& key) const {
    return getStringValue(key);
}

// 获取浮点数数据
float DeviceModel::getFloat(const string& key) const {
    return getFloatValue(key);
}

// 获取整数数据
int DeviceModel::getInt(const string& key) const {
    return getIntValue(key);
}

// 删除数据
void DeviceModel::remove(const string& key) {
    deviceData.erase(key);
}

// 内部获取浮点数方法
float DeviceModel::getFloatValue(const string& key) const {
    auto it = deviceData.find(key);
    if (it != deviceData.end()) {
        try {
            return stof(it->second);
        }
        catch (...) {
            return 0.0f;
        }
    }
    return 0.0f;
}

// 内部获取整数方法
int DeviceModel::getIntValue(const string& key) const {
    auto it = deviceData.find(key);
    if (it != deviceData.end()) {
        try {
            return stoi(it->second);
        }
        catch (...) {
            return 0;
        }
    }
    return 0;
}

// 内部获取字符串方法
string DeviceModel::getStringValue(const string& key) const {
    auto it = deviceData.find(key);
    if (it != deviceData.end()) {
        return it->second;
    }
    return "";
}

// 有符号16位整数转换
int16_t DeviceModel::getSignInt16(uint16_t num) {
    if (num >= pow(2, 15)) {
        num -= pow(2, 16);
    }
    return static_cast<int16_t>(num);
}

// 数据处理
void DeviceModel::onDataReceived(const vector<unsigned char>& data) {
    // 验证设备ID
    string receivedDeviceId(data.begin(), data.begin() + 12);
    if (deviceName != receivedDeviceId) {
        return;
    }

    // 解析时间
    stringstream timeStr;
    timeStr << "20" << setw(2) << setfill('0') << static_cast<int>(data[12]) << "-"
        << setw(2) << setfill('0') << static_cast<int>(data[13]) << "-"
        << setw(2) << setfill('0') << static_cast<int>(data[14]) << " "
        << setw(2) << setfill('0') << static_cast<int>(data[15]) << ":"
        << setw(2) << setfill('0') << static_cast<int>(data[16]) << ":"
        << setw(2) << setfill('0') << static_cast<int>(data[17]) << "."
        << (static_cast<int>(data[19]) << 8 | static_cast<int>(data[18]));
    set("Time", timeStr.str());

    // 解析加速度
    int16_t accXRaw = getSignInt16(static_cast<uint16_t>(data[21]) << 8 | static_cast<uint16_t>(data[20]));
    int16_t accYRaw = getSignInt16(static_cast<uint16_t>(data[23]) << 8 | static_cast<uint16_t>(data[22]));
    int16_t accZRaw = getSignInt16(static_cast<uint16_t>(data[25]) << 8 | static_cast<uint16_t>(data[24]));

    float AccX = static_cast<float>(accXRaw) / 32768.0f * 16.0f;
    float AccY = static_cast<float>(accYRaw) / 32768.0f * 16.0f;
    float AccZ = static_cast<float>(accZRaw) / 32768.0f * 16.0f;

    set("AccX", round(AccX * 1000) / 1000.0f);
    set("AccY", round(AccY * 1000) / 1000.0f);
    set("AccZ", round(AccZ * 1000) / 1000.0f);

    // 解析角速度
    int16_t asXRaw = getSignInt16(static_cast<uint16_t>(data[27]) << 8 | static_cast<uint16_t>(data[26]));
    int16_t asYRaw = getSignInt16(static_cast<uint16_t>(data[29]) << 8 | static_cast<uint16_t>(data[28]));
    int16_t asZRaw = getSignInt16(static_cast<uint16_t>(data[31]) << 8 | static_cast<uint16_t>(data[30]));

    float AsX = static_cast<float>(asXRaw) / 32768.0f * 2000.0f;
    float AsY = static_cast<float>(asYRaw) / 32768.0f * 2000.0f;
    float AsZ = static_cast<float>(asZRaw) / 32768.0f * 2000.0f;

    set("AsX", round(AsX * 1000) / 1000.0f);
    set("AsY", round(AsY * 1000) / 1000.0f);
    set("AsZ", round(AsZ * 1000) / 1000.0f);

    // 解析磁场
    int16_t gXRaw = getSignInt16(static_cast<uint16_t>(data[33]) << 8 | static_cast<uint16_t>(data[32]));
    int16_t gYRaw = getSignInt16(static_cast<uint16_t>(data[35]) << 8 | static_cast<uint16_t>(data[34]));
    int16_t gZRaw = getSignInt16(static_cast<uint16_t>(data[37]) << 8 | static_cast<uint16_t>(data[36]));

    float GX = static_cast<float>(gXRaw) * 100.0f / 1024.0f;
    float GY = static_cast<float>(gYRaw) * 100.0f / 1024.0f;
    float GZ = static_cast<float>(gZRaw) * 100.0f / 1024.0f;

    set("GX", round(GX * 1000) / 1000.0f);
    set("GY", round(GY * 1000) / 1000.0f);
    set("GZ", round(GZ * 1000) / 1000.0f);

    // 解析角度
    int16_t angXRaw = getSignInt16(static_cast<uint16_t>(data[39]) << 8 | static_cast<uint16_t>(data[38]));
    int16_t angYRaw = getSignInt16(static_cast<uint16_t>(data[41]) << 8 | static_cast<uint16_t>(data[40]));
    int16_t angZRaw = getSignInt16(static_cast<uint16_t>(data[43]) << 8 | static_cast<uint16_t>(data[42]));

    float AngX = static_cast<float>(angXRaw) / 32768.0f * 180.0f;
    float AngY = static_cast<float>(angYRaw) / 32768.0f * 180.0f;
    float AngZ = static_cast<float>(angZRaw) / 32768.0f * 180.0f;

    set("AngleX", round(AngX * 100) / 100.0f);
    set("AngleY", round(AngY * 100) / 100.0f);
    set("AngleZ", round(AngZ * 100) / 100.0f);

    // 解析温度
    int16_t tempRaw = getSignInt16(static_cast<uint16_t>(data[45]) << 8 | static_cast<uint16_t>(data[44]));
    float Temp = static_cast<float>(tempRaw) / 100.0f;
    set("Temp", round(Temp * 100) / 100.0f);

    // 解析电量
    uint16_t quantity = static_cast<uint16_t>(data[47]) << 8 | static_cast<uint16_t>(data[46]);
    if (quantity > 396) {
        set("ElectricPercentage", "100");
    }
    else if (quantity > 393) {
        set("ElectricPercentage", "90");
    }
    else if (quantity > 387) {
        set("ElectricPercentage", "75");
    }
    else if (quantity > 382) {
        set("ElectricPercentage", "60");
    }
    else if (quantity > 379) {
        set("ElectricPercentage", "50");
    }
    else if (quantity > 377) {
        set("ElectricPercentage", "40");
    }
    else if (quantity > 373) {
        set("ElectricPercentage", "30");
    }
    else if (quantity > 370) {
        set("ElectricPercentage", "20");
    }
    else if (quantity > 368) {
        set("ElectricPercentage", "15");
    }
    else if (quantity > 350) {
        set("ElectricPercentage", "10");
    }
    else if (quantity > 340) {
        set("ElectricPercentage", "5");
    }
    else {
        set("ElectricPercentage", "0");
    }

    // 解析信号强度
    int16_t rssi = getSignInt16(static_cast<uint16_t>(data[49]) << 8 | static_cast<uint16_t>(data[48]));
    set("Rssi", static_cast<int>(rssi));

    // 解析版本
    int16_t version = getSignInt16(static_cast<uint16_t>(data[51]) << 8 | static_cast<uint16_t>(data[50]));
    set("Version", static_cast<int>(version));

    // 调用回调函数
    if (callback_method) {
        callback_method(this);
    }
}