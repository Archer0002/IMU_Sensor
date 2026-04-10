#pragma once
#include <string>
#include <map>
#include <functional>
#include <vector>

// 设备数据模型类
class DeviceModel {
public:
    using CallbackFunction = std::function<void(DeviceModel*)>;

    // 构造函数
    DeviceModel(const std::string& deviceName, CallbackFunction callback);

    // 数据操作
    void set(const std::string& key, const std::string& value);
    void set(const std::string& key, float value);
    void set(const std::string& key, int value);

    std::string getString(const std::string& key) const;
    float getFloat(const std::string& key) const;
    int getInt(const std::string& key) const;

    void remove(const std::string& key);

    // 数据处理
    void onDataReceived(const std::vector<unsigned char>& data);

    // 获取设备名称
    std::string getDeviceName() const { return deviceName; }

    // 获取设备数据
    const std::map<std::string, std::string>& getDeviceData() const { return deviceData; }

private:
    // 属性
    std::string deviceName;
    std::map<std::string, std::string> deviceData;
    bool isOpen;
    CallbackFunction callback_method;

    // 临时数组
    std::vector<unsigned char> TempBytes;

    // 辅助方法
    static int16_t getSignInt16(uint16_t num);

    // 内部数据获取方法
    float getFloatValue(const std::string& key) const;
    int getIntValue(const std::string& key) const;
    std::string getStringValue(const std::string& key) const;
};
