#include "TcpService.h"
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#include <iostream>
#include <string>
#include <sstream>
#include <vector>


using namespace std;

bool TcpService::winsockInitialized = false;

// 构造函数
TcpService::TcpService(int port, CallbackFunction callback)
    : port(port), serverSocket(INVALID_SOCKET), isOpen(false), callback_method(callback) {
}

// 析构函数
TcpService::~TcpService() {
    stop();
}

// 初始化Winsock
bool TcpService::initializeWinsock() {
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
void TcpService::cleanupWinsock() {
    if (winsockInitialized) {
        WSACleanup();
        winsockInitialized = false;
    }
}

// 启动服务器
bool TcpService::start() {
    if (!initializeWinsock()) {
        return false;
    }

    // 创建Socket
    serverSocket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (serverSocket == INVALID_SOCKET) {
        cerr << "Socket creation failed: " << WSAGetLastError() << endl;
        return false;
    }

    // 设置Socket选项
    int opt = 1;
    if (setsockopt(serverSocket, SOL_SOCKET, SO_REUSEADDR,
        reinterpret_cast<const char*>(&opt), sizeof(opt)) == SOCKET_ERROR) {
        cerr << "Setsockopt failed: " << WSAGetLastError() << endl;
        closesocket(serverSocket);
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

    // 监听端口
    if (listen(serverSocket, SOMAXCONN) == SOCKET_ERROR) {
        cerr << "Listen failed: " << WSAGetLastError() << endl;
        closesocket(serverSocket);
        return false;
    }

    cout << "TCP服务器已启动，监听端口: " << port << endl;
    isOpen = true;

    // 启动接收线程
    receiveThread = thread(&TcpService::onReceive, this);

    return true;
}

// 停止服务器
void TcpService::stop() {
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

        cout << "TCP服务器已停止" << endl;
    }
}

// 接收线程主函数
//void TcpService::onReceive() {
//    while (isOpen) {
//        // 接受客户端连接
//        sockaddr_in clientAddr;
//        int clientAddrSize = sizeof(clientAddr);
//        SOCKET clientSocket = accept(serverSocket,
//            reinterpret_cast<sockaddr*>(&clientAddr),
//            &clientAddrSize);
//
//        if (clientSocket == INVALID_SOCKET) {
//            if (isOpen) {
//                cerr << "Accept failed: " << WSAGetLastError() << endl;
//            }
//            continue;
//        }
//
//
//        // 获取客户端IP地址
//        char clientIP[INET_ADDRSTRLEN];
//        inet_ntop(AF_INET, &(clientAddr.sin_addr), clientIP, INET_ADDRSTRLEN);
//        cout << "接受来自 " << clientIP << ":" << ntohs(clientAddr.sin_port) << " 的连接" << endl;
//
//        // 在新线程中处理客户端
//        thread clientThread(&TcpService::handleClient, this, clientSocket);
//        clientThread.detach(); // 分离线程，让它在后台运行
//    }
//}

// 方案：使用 select() 实现可中断的 accept
void TcpService::onReceive() {
    while (isOpen) {
        // 使用 select 检查是否有新连接（带 100ms 超时）
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(serverSocket, &readSet);

        timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 100000; // 100ms

        int result = select(0, &readSet, nullptr, nullptr, &timeout);

        if (result == SOCKET_ERROR) {
            if (!isOpen) break;
            cerr << "Select failed: " << WSAGetLastError() << endl;
            this_thread::sleep_for(chrono::milliseconds(10));
            continue;
        }

        if (result == 0) {
            // 超时，继续循环检查 isOpen
            continue;
        }

        // 有连接请求
        if (FD_ISSET(serverSocket, &readSet)) {
            sockaddr_in clientAddr;
            int clientAddrSize = sizeof(clientAddr);
            SOCKET clientSocket = accept(serverSocket,
                reinterpret_cast<sockaddr*>(&clientAddr),
                &clientAddrSize);

            if (clientSocket == INVALID_SOCKET) {
                if (!isOpen) break;
                cerr << "Accept failed: " << WSAGetLastError() << endl;
                continue;
            }

            // 获取客户端IP地址
            char clientIP[INET_ADDRSTRLEN];
            inet_ntop(AF_INET, &(clientAddr.sin_addr), clientIP, INET_ADDRSTRLEN);
            cout << "接受来自 " << clientIP << ":" << ntohs(clientAddr.sin_port) << " 的连接" << endl;

            // 在新线程中处理客户端
            thread clientThread(&TcpService::handleClient, this, clientSocket);
            clientThread.detach();
        }
    }
}

// 处理客户端连接
void TcpService::handleClient(SOCKET clientSocket) {
    // 设置接收超时，让 recv 可以定期检查 isOpen
    DWORD timeout = 500; // 500ms
    setsockopt(clientSocket, SOL_SOCKET, SO_RCVTIMEO,
        (const char*)&timeout, sizeof(timeout));
    
    string deviceId;
    vector<unsigned char> buffer(1024);

    try {
        while (isOpen) {
            // 接收数据
            int bytesReceived = recv(clientSocket,
                reinterpret_cast<char*>(buffer.data()),
                buffer.size(), 0);

            //if (bytesReceived <= 0) {
            //    if (bytesReceived == 0) {
            //        cout << "客户端断开连接" << endl;
            //    }
            //    else {
            //        cerr << "接收数据失败: " << WSAGetLastError() << endl;
            //    }
            //    break;
            //}

            if (bytesReceived == SOCKET_ERROR) {
                int error = WSAGetLastError();
                if (error == WSAEWOULDBLOCK || error == WSAETIMEDOUT) {
                    continue; // 超时，继续检查 isOpen
                }
                if (!isOpen) break;
                cerr << "接收数据失败: " << error << endl;
                break;
            }

            if (bytesReceived == 0) {
                cout << "客户端断开连接" << endl;
                break;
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
    }
    catch (const exception& e) {
        cerr << "处理客户端数据时发生异常: " << e.what() << endl;
    }

    // 关闭客户端连接
    closesocket(clientSocket);
}