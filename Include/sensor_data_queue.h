#ifndef SENSOR_DATA_QUEUE_H
#define SENSOR_DATA_QUEUE_H

#include <queue>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <functional>
#include <atomic>
#include <string>
#include <unordered_map> 

// 传感器数据结构
struct SensorData {
    std::string deviceName;
    double timestamp;          // 时间戳（秒，带小数）
    float angleX;
    float angleY;
    float angleZ;
    float velX;                 //X轴的角速度
    // 可扩展更多字段
};

// 线程安全队列模板
template<typename T>
class ThreadSafeQueue {
public:
    void push(T value) {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.push(std::move(value));
        cond_.notify_one();
    }

    bool try_pop(T& value) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) return false;
        value = std::move(queue_.front());
        queue_.pop();
        return true;
    }

    bool wait_and_pop(T& value) {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_.wait(lock, [this] { return !queue_.empty(); });
        value = std::move(queue_.front());
        queue_.pop();
        return true;
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

private:
    mutable std::mutex mutex_;
    std::queue<T> queue_;
    std::condition_variable cond_;
};

// 传感器数据消费者类
class SensorDataConsumer {
public:
    using Callback = std::function<void(const SensorData&)>;

    // 构造函数：注册回调并启动处理线程
    SensorDataConsumer(Callback cb)
        : callback_(cb), running_(true) {
        worker_ = std::thread(&SensorDataConsumer::processLoop, this);
    }

    // 析构函数：停止线程
    ~SensorDataConsumer() {
        stop();
    }

    // 停止处理（等待线程结束）
    void stop() {
        running_ = false;
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    // 向队列添加数据（生产者调用）
    void pushData(const SensorData& data) {
        queue_.push(data);
    }

    // 获取当前队列大小（用于监控）
    size_t queueSize() const {
        return queue_.size();
    }

private:
    void processLoop() {
        while (running_) {
            SensorData data;
            // 使用 try_pop 非阻塞，避免无法退出
            if (queue_.try_pop(data)) {
                if (callback_) {
                    callback_(data);
                }
            }
            else {
                // 无数据时短暂休眠，降低CPU占用
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }

    ThreadSafeQueue<SensorData> queue_;
    Callback callback_;
    std::atomic<bool> running_;
    std::thread worker_;
};

// 一阶低通滤波器类
class LowPassFilter {
public:
    LowPassFilter(float alpha = 0.1f) : alpha_(alpha), has_last_(false), last_value_(0.0f) {}

    // 设置滤波系数（0~1），越小越平滑，滞后越大
    void setAlpha(float alpha) { alpha_ = alpha; }

    // 滤波函数，输入原始值，返回滤波后值
    float filter(float raw) {
        if (!has_last_) {
            last_value_ = raw;
            has_last_ = true;
        }
        else {
            last_value_ = alpha_ * raw + (1.0f - alpha_) * last_value_;
        }
        return last_value_;
    }

    // 重置滤波器
    void reset() { has_last_ = false; }

private:
    float alpha_;
    bool has_last_;
    float last_value_;
};

#endif // SENSOR_DATA_QUEUE_H
