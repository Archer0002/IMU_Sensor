#pragma once
#include <winsock2.h>
#include <ws2tcpip.h>
#include <string>
#include <map>
#include <vector>
#include <functional>
#include <thread>
#include <atomic>
#include <memory>
#include "DeviceModel.h"

#pragma comment(lib, "ws2_32.lib")

class TcpService {
public:
    using CallbackFunction = std::function<void(DeviceModel*)>;

    TcpService(int port, CallbackFunction callback);
    ~TcpService();

    bool start();
    void stop();

private:
    void onReceive();
    void handleClient(SOCKET clientSocket);

    int port;
    SOCKET serverSocket;
    std::atomic<bool> isOpen;
    std::map<std::string, std::shared_ptr<DeviceModel>> deviceList;
    std::vector<unsigned char> tempBuffer;
    CallbackFunction callback_method;
    std::thread receiveThread;

    // Windows Socket初始化
    static bool initializeWinsock();
    static void cleanupWinsock();

    static bool winsockInitialized;
};
