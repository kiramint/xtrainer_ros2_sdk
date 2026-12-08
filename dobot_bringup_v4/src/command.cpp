#include <dobot_bringup/command.h>
#include <iostream>
#include <chrono>
#include <thread>

#ifndef DEBUG
#define DEBUG 0
#endif
CRCommanderRos2::CRCommanderRos2(const std::string &ip)
    : current_joint_{}, tool_vector_{}, is_running_(false)
{
    is_running_ = false;
    real_time_data_ = std::make_shared<RealTimeData>();
    real_time_tcp_ = std::make_shared<TcpClient>(ip, 30004);
    dash_board_tcp_ = std::make_shared<TcpClient>(ip, 29999);
}

CRCommanderRos2::~CRCommanderRos2()
{
    is_running_ = false;
    thread_->join();
}

void CRCommanderRos2::getCurrentJointStatus(double *joint)
{
    mutex_.lock();
    memcpy(joint, current_joint_, sizeof(current_joint_));
    mutex_.unlock();
}

void CRCommanderRos2::getToolVectorActual(double *val)
{
    mutex_.lock();
    memcpy(val, tool_vector_, sizeof(tool_vector_));
    mutex_.unlock();
}

void CRCommanderRos2::recvTask()
{
    auto next_rt_connect = std::chrono::steady_clock::time_point::min();
    auto next_dash_connect = std::chrono::steady_clock::time_point::min();

    while (is_running_)
    {
        const auto now = std::chrono::steady_clock::now();

        if (real_time_tcp_->isConnect())
        {
            try
            {
                RealTimeData local_data{};
                uint8_t *tmpData = reinterpret_cast<uint8_t *>(&local_data);
                if (real_time_tcp_->tcpRecvExact(tmpData, sizeof(RealTimeData), 2000))
                {
                    if (local_data.len != 1440)
                    {
                        // 1440 字节帧头不对齐时立刻重连，避免 TCP 流永久失步导致 TF 冻结
                        RCLCPP_WARN(
                            rclcpp::get_logger("CRCommanderRos2"),
                            "RealTime frame desync (len=%u != 1440), reconnecting real_time_tcp_",
                            static_cast<unsigned int>(local_data.len));
                        real_time_tcp_->disConnect();
                        next_rt_connect = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
                        continue;
                    }

                    mutex_.lock();
                    memcpy(real_time_data_.get(), &local_data, sizeof(RealTimeData));
                    for (uint32_t i = 0; i < 6; i++)
                        current_joint_[i] = deg2Rad(local_data.q_actual[i]);

                    memcpy(tool_vector_, local_data.tool_vector_actual, sizeof(tool_vector_));
                    mutex_.unlock();
                }
                else
                {
                    std::cout << "tcp recv timeout" << std::endl;
                }
            }
            catch (const TcpClientException &err)
            {
                real_time_tcp_->disConnect();
                next_rt_connect = std::chrono::steady_clock::now() + std::chrono::seconds(3);
                std::cout << "tcp recv error : " << err.what() << std::endl;
            }
        }
        else if (now >= next_rt_connect)
        {
            try
            {
                real_time_tcp_->connect();
            }
            catch (const TcpClientException &err)
            {
                std::cout << "real_time tcp connect error : " << err.what() << std::endl;
                next_rt_connect = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            }
        }

        if (!dash_board_tcp_->isConnect() && std::chrono::steady_clock::now() >= next_dash_connect)
        {
            try
            {
                dash_board_tcp_->connect();
            }
            catch (const TcpClientException &err)
            {
                std::cout << "dashboard tcp connect error : " << err.what() << std::endl;
                next_dash_connect = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            }
        }

        if (!real_time_tcp_->isConnect())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
}

void CRCommanderRos2::init()
{
    try
    {
        is_running_ = true;
        thread_ = std::unique_ptr<std::thread>(new std::thread(&CRCommanderRos2::recvTask, this));
    }
    catch (const TcpClientException &err)
    {
        std::cout << "Commander : %s" << std::endl;
    }
}
int stringToInt(const std::string& str) {
    return std::atoi(str.c_str());
}
void CRCommanderRos2::doTcpCmd(std::shared_ptr<TcpClient> &tcp, const char *cmd, int32_t &err_id,
                               std::vector<std::string> &result)
{
    std::ignore = result;
    std::lock_guard<std::mutex> tcp_lock(tcp_mutex_);
    err_id = -1;
    try
    {
        char buf[1024];
        memset(buf, 0, sizeof(buf));
#if DEBUG
        auto currentTime = std::chrono::system_clock::now();
        auto currentTime_ms = std::chrono::time_point_cast<std::chrono::milliseconds>(currentTime);
        auto valueMS = currentTime_ms.time_since_epoch().count();
        std::cout <<"time: "<<valueMS <<"  tcp send cmd :" << cmd << std::endl;
#endif

        tcp->tcpSend(cmd, strlen(cmd));
        if (!tcp->tcpRecvUntil(buf, sizeof(buf), ';', 5000))
        {
            // 没有 ';' 就一直读会把 Dashboard 互斥锁占死, 后续 Enable/Disable 全部排队。
            // 断开后由 recvTask 重连, 避免半包留在旧 socket 里污染下一条指令。
            tcp->disConnect();
            std::cout << "tcp cmd timeout: " << cmd << std::endl;
            return;
        }
        std::string str(buf);
        size_t comma = str.find(',');
        if (comma != std::string::npos && comma > 0)
        {
            err_id = stringToInt(str.substr(0, comma));
        }
        else
        {
            size_t brace = str.find('{');
            if (brace != std::string::npos && brace > 0)
                err_id = stringToInt(str.substr(0, brace));
        }
#if DEBUG
        std::cout << "ErrorID: " << err_id << std::endl;
        std::cout << "tcp recv feedback : " << buf << std::endl;
#endif
    }
    catch (const std::logic_error &err)
    {
        std::cout << "tcpDoCmd failed " << std::endl;
    }
}


void CRCommanderRos2::doTcpCmd_f(std::shared_ptr<TcpClient> &tcp, const char *cmd, int32_t &err_id,std::string &mode_id,
                               std::vector<std::string> &result)
{
    std::ignore = result;
    std::lock_guard<std::mutex> tcp_lock(tcp_mutex_);
    err_id = -1;
    try
    {
        char buf[1024];
        memset(buf, 0, sizeof(buf));
#if DEBUG
        auto currentTime = std::chrono::system_clock::now();
        auto currentTime_ms = std::chrono::time_point_cast<std::chrono::milliseconds>(currentTime);
        auto valueMS = currentTime_ms.time_since_epoch().count();
        std::cout <<"time: "<<valueMS <<"  tcp send cmd :" << cmd << std::endl;
#endif
        tcp->tcpSend(cmd, strlen(cmd));
        if (!tcp->tcpRecvUntil(buf, sizeof(buf), ';', 5000))
        {
            tcp->disConnect();
            std::cout << "tcp cmd timeout: " << cmd << std::endl;
            return;
        }
        std::string str(buf);
        size_t comma = str.find(',');
        if (comma != std::string::npos && comma > 0)
        {
            err_id = stringToInt(str.substr(0, comma));
        }
        size_t pose1 = str.find('{');
        size_t pose2 = str.find('}');
        if (pose1 != std::string::npos && pose2 != std::string::npos && pose2 >= pose1)
        {
            if (err_id == -1 && pose1 > 0)
                err_id = stringToInt(str.substr(0, pose1));
            mode_id = str.substr(pose1, pose2 - pose1 + 1);
        }
#if DEBUG
        std::cout << "ErrorID: " << err_id << std::endl;
        std::cout << "tcp recv feedback : " << buf << std::endl;
#endif
    }
    catch (const std::logic_error &err)
    {
        std::cout << "tcpDoCmd failed " << std::endl;
    }
}

bool CRCommanderRos2::callRosService(const std::string cmd, int32_t &err_id)
{
    try
    {
        std::vector<std::string> result_;
        doTcpCmd(this->dash_board_tcp_, cmd.c_str(), err_id, result_);
        return true;
    }
    catch (const TcpClientException &err)
    {
        std::cout << "%s" << std::endl;
        err_id = -1;
        return false;
    }
}
bool CRCommanderRos2::callRosService_f(const std::string cmd, int32_t &err_id,std::string &mode_id)
{
    try
    {
        std::vector<std::string> result_;
        doTcpCmd_f(this->dash_board_tcp_, cmd.c_str(), err_id,mode_id, result_);
        return true;
    }
    catch (const TcpClientException &err)
    {
        std::cout << "%s" << std::endl;
        err_id = -1;
        return false;
    }
}
bool CRCommanderRos2::callRosService(const std::string cmd, int32_t &err_id, std::vector<std::string> &result_)
{
    try
    {
        doTcpCmd(this->dash_board_tcp_, cmd.c_str(), err_id, result_);
        return true;
    }
    catch (const TcpClientException &err)
    {
        std::cout << "%s" << std::endl;
        err_id = -1;
        return false;
    }
}

bool CRCommanderRos2::isEnable() const
{
    return real_time_data_->robot_mode == 5;
}

bool CRCommanderRos2::isConnected() const
{
    bool dash_connected = dash_board_tcp_->isConnect();
    bool real_time_connected = real_time_tcp_->isConnect();
    
    // 仅在连接断开时打印日志，帮助分析问题
    static bool last_connected = true;
    bool current_connected = dash_connected && real_time_connected;
    
    if (!current_connected && last_connected) {
        RCLCPP_WARN(rclcpp::get_logger("CRCommanderRos2"), 
                    "Robot disconnected - Dashboard: %s, Real-time: %s", 
                    dash_connected ? "connected" : "disconnected", 
                    real_time_connected ? "connected" : "disconnected");
    }
    last_connected = current_connected;
    
    return current_connected;
}

uint16_t CRCommanderRos2::getRobotMode() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<uint16_t>(real_time_data_->robot_mode);
}

RealTimeData CRCommanderRos2::getRealData() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return *real_time_data_;
}
