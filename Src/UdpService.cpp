#include "UdpService.h"
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#include <iostream>
#include <string>
#include <vector>

using namespace std;

bool UdpService::winsockInitialized = false;

// 构造函数
UdpService::UdpService(int port, CallbackFunction callback)
    : port(port), serverSocket(INVALID_SOCKET), isOpen(false), callback_method(callback) {
}

// 析构函数
UdpService::~UdpService() {
    stop();
}

// 初始化Winsock
bool UdpService::initializeWinsock() {
    if (!winsockInitialized) {
        WSADATA wsaData;
        int result = WSAStartup(MAKEWORD(2, 2), &wsaData);
        if (result != 0) {
            cerr << "WSAStartup failed: " << result << endl;
            return false;
        }
        winsockInitialized = true;
    }
    return true;
}

// 清理Winsock
void UdpService::cleanupWinsock() {
    if (winsockInitialized) {
        WSACleanup();
        winsockInitialized = false;
    }
}

// 启动服务器
bool UdpService::start() {
    if (!initializeWinsock()) {
        return false;
    }

    // 创建UDP Socket
    serverSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (serverSocket == INVALID_SOCKET) {
        cerr << "UDP Socket creation failed: " << WSAGetLastError() << endl;
        return false;
    }

    // 绑定地址和端口
    sockaddr_in serverAddr;
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_addr.s_addr = INADDR_ANY;
    serverAddr.sin_port = htons(port);

    if (::bind(serverSocket, reinterpret_cast<sockaddr*>(&serverAddr), sizeof(serverAddr)) == SOCKET_ERROR) {
        cerr << "Bind failed: " << WSAGetLastError() << endl;
        closesocket(serverSocket);
        return false;
    }

    // start() 中添加
    DWORD timeout = 1000;
    setsockopt(serverSocket, SOL_SOCKET, SO_RCVTIMEO,
        (const char*)&timeout, sizeof(timeout));

    cout << "UDP服务器已启动，监听端口: " << port << endl;
    isOpen = true;

    // 启动接收线程
    receiveThread = thread(&UdpService::onReceive, this);

    return true;
}

// 停止服务器
void UdpService::stop() {
    if (isOpen) {
        isOpen = false;

        // 关闭服务器Socket
        if (serverSocket != INVALID_SOCKET) {
            closesocket(serverSocket);
            serverSocket = INVALID_SOCKET;
        }

        // 等待线程结束
        if (receiveThread.joinable()) {
            receiveThread.join();
        }

        // 清理设备列表
        deviceList.clear();
        tempBuffer.clear();

        cout << "UDP服务器已停止" << endl;
    }
}

// 接收线程主函数
void UdpService::onReceive() {
    vector<unsigned char> buffer(1024);
    sockaddr_in clientAddr;
    int clientAddrSize = sizeof(clientAddr);
    string deviceId;

    while (isOpen) {
        try {
            // 接收UDP数据包
            int bytesReceived = recvfrom(serverSocket,
                reinterpret_cast<char*>(buffer.data()),
                buffer.size(),
                0,
                reinterpret_cast<sockaddr*>(&clientAddr),
                &clientAddrSize);

            //if (bytesReceived <= 0) {
            //    if (WSAGetLastError() != WSAEWOULDBLOCK) {
            //        cerr << "接收数据失败: " << WSAGetLastError() << endl;
            //    }
            //    continue;
            //}

            if (bytesReceived <= 0) {
                int error = WSAGetLastError();
                if (error == WSAEWOULDBLOCK || error == WSAETIMEDOUT) {
                    continue; // 超时，继续检查 isOpen
                }
                if (!isOpen) break; // 服务器已停止
                cerr << "接收UDP数据失败: " << error << endl;
                continue;
            }

            // 处理接收到的每个字节
            for (int i = 0; i < bytesReceived; i++) {
                unsigned char byte = buffer[i];
                tempBuffer.push_back(byte);

                // 检查数据包头
                if (tempBuffer.size() == 2) {
                    if (tempBuffer[0] != 0x57 || tempBuffer[1] != 0x54) {
                        tempBuffer.erase(tempBuffer.begin());
                        continue;
                    }
                }

                // 提取设备ID
                if (tempBuffer.size() == 12) {
                    deviceId = string(tempBuffer.begin(), tempBuffer.end());
                    if (deviceList.find(deviceId) == deviceList.end()) {
                        deviceList[deviceId] = make_shared<DeviceModel>(deviceId, callback_method);
                        cout << "发现新设备: " << deviceId << endl;
                    }
                }

                // 数据分包处理
                if (tempBuffer.size() == 54) {
                    auto it = deviceList.find(deviceId);
                    if (it != deviceList.end()) {
                        it->second->onDataReceived(tempBuffer);
                    }
                    tempBuffer.clear();
                }
            }
        }
        catch (const exception& e) {
            cerr << "处理UDP数据时发生异常: " << e.what() << endl;
            tempBuffer.clear();
        }
    }
}