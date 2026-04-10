// IMU_Sensor.cpp: 定义应用程序的入口点。
//

#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>
#include "TcpService.h"
#include "UdpService.h"
#include "MedianFilter.h"
#include <fstream>
#include <mutex>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <memory>
#include "sensor_data_queue.h"
#include "Linear_Mapping.h"
#include <math.h>
#include <cmath>

#ifdef _WIN32
#include <windows.h>
#include <conio.h>      // _kbhit
#endif

using namespace std;


// 全局对象,用于映射关节角度
AngleMapper g_kneeMapper;
AngleMapper g_ankleMapper;

// 全局滤波器（增强平滑）
MedianFilter<double> PhaseMedianFilter(9);
LowPassFilter PhaseLPFilter(0.08);
LowPassFilter AngleKneeLP(0.1);
LowPassFilter AngleAnkleLP(0.1);

MedianFilter<double> AngleMedianFilter(9);//对大腿角度中值滤波
MedianFilter<double> VelMedianFilter(9);//对大腿角速度中值滤波
LowPassFilter AngleLPFilter(0.1);//对大腿角度的低通滤波
LowPassFilter VelLPFilter(0.08);//对大腿角速度的低通滤波
/*==================================================================================================*/

// 行走状态枚举
enum class WalkState {
    Walking,    // 行走中
    Stopped     // 停止
};

// 每个设备的状态信息
struct WalkStateInfo {
    WalkState state = WalkState::Walking;   // 初始假设行走（可根据实际情况调整）
    int holdCount = 0;                      // 连续低于阈值的计数（停止检测用）
    int startHoldCount = 0;                 // 连续高于阈值的计数（启动检测用）
    double stopTimestamp = 0.0;             // 停止事件发生的时间戳
    double startTimestamp = 0.0;            // 启动事件发生的时间戳
};

// 全局状态映射（支持多设备）
std::unordered_map<std::string, WalkStateInfo> g_walkStates;
std::mutex g_walkMutex;                     // 保护状态访问（虽然消费者单线程，但保留用于扩展）

// 检测参数
const float VEL_THRESHOLD = 5.0f;           // 角速度阈值（°/s）
const int STOP_HOLD_COUNT = 50;             // 停止所需连续低于阈值的点数（200Hz下0.2秒）
const int START_HOLD_COUNT = 20;            // 启动所需连续高于阈值的点数（0.1秒）

/*==================================================================================================*/
constexpr double PI = 3.14159265358979323846;
float AngleX_max = 10;
float AngleX_min = -40;
float VelX_max = 50;
float VelX_min = -100;
//变换参数计算
float scale_param = fabsf(VelX_max - VelX_min) / fabsf(AngleX_max - AngleX_min);
float shift_angle_param = - (AngleX_max + AngleX_min) / 2;
float shift_vel_param = - (VelX_max + VelX_min) / 2;
//定义全局步态相位（原子操作，线程安全）
std::atomic<float> gait_phase{ 0.0f };

/*==================================================================================================*/

// 全局运行标志
atomic<bool> running(true);

// 消费者对象（全局，便于回调访问）
unique_ptr<SensorDataConsumer> g_consumer;


// 文件写入相关（在消费者线程中使用，无需额外锁）
ofstream g_csvFile;
once_flag g_fileInitFlag;
const char* CSV_PATH = R"(D:\Robotic\下肢假肢\毕业设计\传感器\数据\sensor_data_phase_7.csv)";//保存数据的路径
//const wchar_t* CSV_PATH = LR"(D:\Robotic\下肢假肢\毕业设计\传感器\数据\sensor_data.csv)";//保存数据的路径,使用宽字符路径，防止中文编码错误
const char* Knee_PATH = R"(D:\Robotic\下肢假肢\毕业设计\传感器\数据\phase_knee.csv)";
const char* Ankle_PATH = R"(D:\Robotic\下肢假肢\毕业设计\传感器\数据\phase_ankle.csv)";


// 角度极值检测相关结构（每个设备独立）
struct AngleExtremumState {
    float prevValue;      // 上一个值
    float prevPrevValue;  // 上上一个值
    int trend;            // 趋势：1 上升，-1 下降，0 未知或持平
    bool hasPrev;         // 是否有上一个值
    bool hasPrevPrev;     // 是否有上上个值
};
unordered_map<string, AngleExtremumState> g_angleExtremumStates;
mutex g_angleExtremumMutex;   // 保护极值状态（消费者单线程，但为了扩展可保留）

// 角速度极值检测状态（每个设备独立）
struct VelExtremumState {
    float prevValue;
    float prevPrevValue;
    int trend;          // 1:上升, -1:下降, 0:持平
    bool hasPrev;
    bool hasPrevPrev;
};
unordered_map<string, VelExtremumState> g_velExtremumStates;
mutex g_velExtremumMutex;   // 如果消费者线程未来可能多线程，则保留

//// 角速度计算相关（每个设备独立）
//struct DeviceAngularState {
//    float lastAngle;
//    double lastTimestamp;
//    bool hasLast;
//};
//unordered_map<string, DeviceAngularState> g_angularStates;

// 队列大小监控周期
const size_t QUEUE_WARN_THRESHOLD = 1000;  // 警告阈值

// 初始化CSV文件（只调用一次）
void initCsvFile() {
    g_csvFile.open(CSV_PATH, std::ios::out | std::ios::trunc);//注意修改文件名以保存旧数据，写入模式为覆盖，若无文件则自动创建"sensor_data.csv"
    //检测文件是否打开
    if (!g_csvFile.is_open()) {
        std::cerr << "文件打开失败！" << std::endl;
    }

    if (g_csvFile.is_open() && g_csvFile.tellp() == 0) {
        // 写入表头（如果文件为空）
        g_csvFile << "Timestamp,DeviceID,AngleX,AngleY,AngleZ,VelX,AngleLocalMax,AngleLocalMin,VelLocalMax,VelLocalMin,Phase,kneeAngle,ankleAngle\n";
        cout << "数据文件已创建: " << CSV_PATH << endl;
    }
}

// 消费者处理回调（在消费者线程中执行）
void processSensorData(const SensorData& data) {
    // 初始化CSV文件（线程安全，仅一次）
    call_once(g_fileInitFlag, initCsvFile);

    //// 角速度计算（使用时间戳差）
    //float velX = 0.0f;
    //{
    //    auto& state = g_angularStates[data.deviceName];
    //    if (state.hasLast) {
    //        double dt = data.timestamp - state.lastTimestamp;
    //        if (dt > 0) {
    //            velX = (data.angleX - state.lastAngle) / static_cast<float>(dt);
    //        }
    //    }
    //    state.lastAngle = data.angleX;
    //    state.lastTimestamp = data.timestamp;
    //    state.hasLast = true;
    //}

    // 角度极值检测
    bool isAngleMax = false;
    bool isAngleMin = false;
    {
        lock_guard<mutex> lock(g_angleExtremumMutex);
        auto& est = g_angleExtremumStates[data.deviceName];
        if (!est.hasPrev) {
            // 第一个点，无历史
            est.prevValue = data.angleX;
            est.hasPrev = true;
        }
        else if (!est.hasPrevPrev) {
            // 第二个点，可以判断趋势
            est.prevPrevValue = est.prevValue;
            est.prevValue = data.angleX;
            est.hasPrevPrev = true;
            // 计算趋势（上升/下降）
            if (data.angleX > est.prevPrevValue) est.trend = 1;
            else if (data.angleX < est.prevPrevValue) est.trend = -1;
            else est.trend = 0;
        }
        else {
            // 有至少两个历史点，可以检测极值
            float curr = data.angleX;
            float prev = est.prevValue;
            float prevPrev = est.prevPrevValue;
            int newTrend = 0;
            if (curr > prev) newTrend = 1;
            else if (curr < prev) newTrend = -1;
            else newTrend = 0;

            // 趋势变化检测极值
            if (est.trend == 1 && newTrend == -1) {
                isAngleMax = true;   // 前一个点（prev）是局部极大
                /*cout << ">>> 设备 " << data.deviceName << " 局部极大值: " << prev << "°" << endl;*/
            }
            else if (est.trend == -1 && newTrend == 1) {
                isAngleMin = true;   // 前一个点（prev）是局部极小
                /*cout << "<<< 设备 " << data.deviceName << " 局部极小值: " << prev << "°" << endl;*/
            }

            // 更新状态
            est.prevPrevValue = prev;
            est.prevValue = curr;
            est.trend = newTrend;
        }
    }

    // 角速度极值检测
    bool isVelMax = false, isVelMin = false;
    {
        lock_guard<mutex> lock(g_velExtremumMutex);
        auto& est = g_velExtremumStates[data.deviceName];
        if (!est.hasPrev) {
            est.prevValue = data.velX;
            est.hasPrev = true;
        }
        else if (!est.hasPrevPrev) {
            est.prevPrevValue = est.prevValue;
            est.prevValue = data.velX;
            est.hasPrevPrev = true;
            if (data.velX > est.prevPrevValue) est.trend = 1;
            else if (data.velX < est.prevPrevValue) est.trend = -1;
            else est.trend = 0;
        }
        else {
            float curr = data.velX;
            float prev = est.prevValue;
            float prevPrev = est.prevPrevValue;
            int newTrend = 0;
            if (curr > prev) newTrend = 1;
            else if (curr < prev) newTrend = -1;
            else newTrend = 0;

            if (est.trend == 1 && newTrend == -1) {
                isVelMax = true;
                /*cout << ">>> 设备 " << data.deviceName << " 角速度局部极大值: " << prev << "°/s" << endl;*/
            }
            else if (est.trend == -1 && newTrend == 1) {
                isVelMin = true;
                /*cout << "<<< 设备 " << data.deviceName << " 角速度局部极小值: " << prev << "°/s" << endl;*/
            }

            est.prevPrevValue = prev;
            est.prevValue = curr;
            est.trend = newTrend;
        }
    }

    //计算步态相位
    float angleX_scaled = scale_param * (AngleLPFilter.filter (AngleMedianFilter.update (data.angleX) ) + shift_angle_param);
    float velX_scaled = - (VelLPFilter.filter (VelMedianFilter.update (data.velX) ) + shift_vel_param);
    gait_phase = atan2(velX_scaled, angleX_scaled);
    //定义归一化步态相位[0,1)
    float gait_phase_norm = (gait_phase / (2 * PI)) + 0.5f;
    if (gait_phase_norm >= 1.0f) gait_phase_norm -= 1.0f;    // 边界处理（通常不会正好等于1）

    // 映射膝关节角度
    double kneeAngle = 0.0;
    if (g_kneeMapper.isValid()) {
        kneeAngle = g_kneeMapper.getAngle(gait_phase_norm);
    }
    else {
        // 可以打印一次警告，或使用默认值
        static bool knee_warned = false;
        if (!knee_warned) {
            std::cerr << "膝关节曲线未加载，膝关节角度输出为0" << std::endl;
            knee_warned = true;
        }
    }

    // 映射踝关节角度
    double ankleAngle = 0.0;
    if (g_ankleMapper.isValid()) {
        ankleAngle = g_ankleMapper.getAngle(gait_phase_norm);
    }
    else {
        // 可以打印一次警告，或使用默认值
        static bool ankle_warned = false;
        if (!ankle_warned) {
            std::cerr << "踝关节曲线未加载，踝关节角度输出为0" << std::endl;
            ankle_warned = true;
        }
    }

    // 行走停止/启动检测
    {
        std::lock_guard<std::mutex> lock(g_walkMutex);
        auto& ws = g_walkStates[data.deviceName];
        float absVel = std::fabs(data.velX);
        float absAngle = std::fabs(data.angleX);

        if (ws.state == WalkState::Walking) {
            // 行走状态：检测是否停止
            if (absVel < VEL_THRESHOLD) {
                ws.holdCount++;
                if ((ws.holdCount >= STOP_HOLD_COUNT) && (absAngle <= 5.0)) {
                    // 停止事件触发
                    ws.state = WalkState::Stopped;
                    ws.stopTimestamp = data.timestamp;
                    std::cout << "[停止] 设备 " << data.deviceName
                        << " 于时间 " << std::fixed << std::setprecision(3) << ws.stopTimestamp
                        << " 停止" << std::endl;
                    ws.holdCount = 0;
                }
            }
            else {
                // 角速度超过阈值，重置计数器
                ws.holdCount = 0;
            }
        }
        else { // 当前处于停止状态
            // 停止状态：检测是否启动
            if (absVel >= VEL_THRESHOLD) {
                ws.startHoldCount++;
                if (ws.startHoldCount >= START_HOLD_COUNT) {
                    // 启动事件触发
                    ws.state = WalkState::Walking;
                    ws.startTimestamp = data.timestamp;
                    std::cout << "[启动] 设备 " << data.deviceName
                        << " 于时间 " << std::fixed << std::setprecision(3) << ws.startTimestamp
                        << " 启动" << std::endl;
                    ws.startHoldCount = 0;
                }
            }
            else {
                // 角速度低于阈值，重置启动计数器
                ws.startHoldCount = 0;
            }
        }
    }


    // 写入CSV文件
    if (g_csvFile.is_open()) {
        g_csvFile << std::fixed << std::setprecision(3)
            << data.timestamp << ","
            << data.deviceName << ","
            << data.angleX << ","
            << data.angleY << ","
            << data.angleZ << ","
            << data.velX << ","
            << (isAngleMax ? "1" : "0") << ","
            << (isAngleMin ? "1" : "0") << ","
            << (isVelMax ? "1" : "0") << ","
            << (isVelMin ? "1" : "0") << ","
            << gait_phase_norm << ","
            << kneeAngle << ","
            << ankleAngle << "\n";
        //g_csvFile.flush();  // 可选，确保实时写入
    }

    // 打印到控制台（可选）
    // cout << "设备 " << data.deviceName << " 角度X: " << data.angleX << "° 角速度: " << velX << "°/s" << endl;
}


// 服务器数据更新回调（在接收线程中执行）
void updateData(DeviceModel* device) {
    
    // 快速打包数据入队，不进行任何耗时操作
    SensorData data;
    data.deviceName = device->getDeviceName();
    

    // 获取当前系统时间戳（秒，带毫秒）
    auto now = chrono::system_clock::now();
    auto now_ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch()).count();
    data.timestamp = static_cast<double>(now_ms) / 1000.0;

    // 直接打印设备数据
    // const auto& data = device->getDeviceData();
    // for (const auto& [key, value] : data) {
    //     cout << key << ": " << value << endl;
    // }
    // cout << "------------------------" << endl;

    data.angleX = device->getFloat("AngleX");
    data.angleY = device->getFloat("AngleY");
    data.angleZ = device->getFloat("AngleZ");
    data.velX = device->getFloat("AsX");
    // 如果有其他数据也可添加

    g_consumer->pushData(data);

}

// 信号处理函数
#ifdef _WIN32
// Windows 控制台控制事件回调（Ctrl-C、Ctrl-Break、关闭窗口都会进来）
BOOL WINAPI ConsoleHandler(DWORD fdwCtrlType)
{
    switch (fdwCtrlType)
    {
    case CTRL_C_EVENT:
    case CTRL_BREAK_EVENT:
    case CTRL_CLOSE_EVENT:
        std::cout << "接收到停止信号，正在关闭服务器..." << std::endl;
        running = false;          // 让主循环退出
        return TRUE;              // 返回 TRUE 表示“已处理”
    default:
        return FALSE;
    }
}
#endif

int main() {
    // 注册信号处理
#ifdef _WIN32
    SetConsoleCtrlHandler(ConsoleHandler, TRUE);   // 注册
#endif

    cout << "传感器数据服务器" << endl;
    cout << "选择服务器类型:" << endl;
    cout << "1. TCP服务器" << endl;
    cout << "2. UDP服务器" << endl;
    cout << "请选择 (1/2): ";

    int choice;
    cin >> choice;

    // 创建消费者对象（在服务器启动前）
    g_consumer = make_unique<SensorDataConsumer>(processSensorData);

    // 加载膝关节曲线（两列：phase, angle）
    if (!g_kneeMapper.loadCurveFromFile(Knee_PATH)) {
        std::cerr << "警告：未能加载膝关节曲线，将输出默认值0" << std::endl;
    }

    // 加载踝关节曲线（两列：phase, angle）
    if (!g_ankleMapper.loadCurveFromFile(Ankle_PATH)) {
        std::cerr << "警告：未能加载膝关节曲线，将输出默认值0" << std::endl;
    }

    unique_ptr<TcpService> tcpServer;
    unique_ptr<UdpService> udpServer;

    if (choice == 1) {
        // 创建TCP服务器
        tcpServer = make_unique<TcpService>(1399, updateData);
        if (!tcpServer->start()) {
            cerr << "TCP服务器启动失败" << endl;
            return 1;
        }
        cout << "TCP服务器已启动，按Ctrl+C停止服务器" << endl;
    }
    else if (choice == 2) {
        // 创建UDP服务器
        udpServer = make_unique<UdpService>(1399, updateData);
        if (!udpServer->start()) {
            cerr << "UDP服务器启动失败" << endl;
            return 1;
        }
        cout << "UDP服务器已启动，按Ctrl+C停止服务器" << endl;
    }
    else {
        cerr << "无效的选择" << endl;
        return 1;
    }


    // 主循环：监控队列大小，并保持程序运行
    while (running) {
        this_thread::sleep_for(chrono::seconds(1));

        // 监控队列大小
        size_t qsize = g_consumer->queueSize();
        if (qsize > QUEUE_WARN_THRESHOLD) {
            cout << "[警告] 数据队列堆积: " << qsize << " 条，可能处理速度不足！" << endl;
        }
    }

    // 停止服务器
    if (tcpServer) {
        tcpServer->stop();
    }
    if (udpServer) {
        udpServer->stop();
    }


    // 停止消费者，等待处理完剩余数据
    g_consumer->stop();
    

    // 关闭CSV文件
    if (g_csvFile.is_open()) {
        g_csvFile.close();
        cout << "数据已保存至: " << CSV_PATH << endl;
    }

    cout << "服务器已停止，程序退出" << endl;

    

    return 0;
}
