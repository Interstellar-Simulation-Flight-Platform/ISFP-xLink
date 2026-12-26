#ifndef NETWORK_MANAGER_H
#define NETWORK_MANAGER_H

// NetworkManager (src/network_manager.cpp): TCP server, JSON 收发与解析

#include "isfp_base.h"

namespace ISFP {
    // Network manager class - acts as TCP server
    class NetworkManager {
    public:
        NetworkManager();
        ~NetworkManager();

        bool Initialize();
        void Shutdown();

        bool StartServer(int port);  // Start listening
        void StopServer();
        bool IsClientConnected() const { return client_connected_; }

        bool SendData(const FlightData& data);
        bool SendJson(const std::string& json_str);

        // MainTread
        void QueueMainThreadTask(MainThreadTaskType task_type);
        static float MainThreadFlightLoop(
            float inElapsedSinceLastCall,
            float inElapsedTimeSinceLastFlightLoop,
            int inCounter,
            void* inRefcon
        );

        // For receiving data from client
        void StartRcvThread();
        void StopRcvThread();

    private:
        void ServerLoop();  // Accept connections
        void ClientLoop();  // Handle client communication

        SOCKET listen_socket_;
        SOCKET client_socket_;
        std::atomic<bool> server_running_;
        std::atomic<bool> client_connected_;

        int port_;

        std::thread server_thread_;
        std::mutex socket_mutex_;

        WSADATA wsa_data_;
        bool wsa_initialized_;

        // MainThread
        std::queue<MainThreadTask> main_thread_tasks_;
        std::mutex main_thread_mutex_;
        std::condition_variable main_thread_cv_;
        bool main_thread_callback_registered_ = false;
        XPLMFlightLoopID flight_loop_id_ = nullptr;

        // For receiving data from client. 接收缓冲是 RevData 内的局部变量:
        // 新实例启动时旧线程可能仍存活 (detach), 共享成员会并发写坏堆 (C1)
        std::thread Rcv_Thread;
        std::atomic<bool> running_{true};
        int rcv_epoch_{0};  // Incremented on each StartRcvThread() to detect stale RevData instances
        void RevData(int epoch);
        void ProcessRcvJson(const std::string& json_str);
    };

    // Global instances (defined in main.cpp)
    extern NetworkManager* g_network;
    extern int g_port;
    extern std::atomic<bool> g_fsd_enabled;

} // namespace ISFP

#endif // NETWORK_MANAGER_H
