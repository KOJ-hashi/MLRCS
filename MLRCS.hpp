#ifndef INCLUDED_MLRCS_H
#define INCLUDED_MLRCS_H

#include "mbed.h"
#include "EthernetInterface.h"
#include "rtos.h"
#include "CANManager.h"

#include <cstdint>
#include <cstddef>
#include <vector>

static constexpr size_t LAN_HEADER_SIZE = 14;
static constexpr size_t LAN_MAX_PAYLOAD = 1200;


enum PacketType : uint8_t {
    GAMEPAD_DATA = 1,
    PING = 2,
    PONG = 3,
    ODOMETRY_DATA = 4,
    SERIAL_TX = 6,
    ROBOT_COMMAND = 7
};

//contoller
enum class Controller : uint8_t{
    ONE = 0
};

enum class Axis : uint8_t{
    LX = 0,
    LY = 1,
    RX = 2,
    RY = 3,
};

enum class Trigger : uint8_t{
    L2 = 0,
    R2 = 1,
};

enum class Button : uint8_t{
    CROSS = 0,
    CIRCLE = 1,
    SQUARE = 2,
    TRIANGLE = 3,
    L1 = 4,
    R1 = 5,
    L2 = 6,
    R2 = 7,
    SHARE = 8,
    OPTIONS = 9,
    L3 = 10,
    R3 = 11,
    UP = 12,
    DOWN = 13,
    LEFT = 14,
    RIGHT = 15,
    PSBUTTON = 16,
    CUSTOM1 = 17,
    CUSTOM2 = 18,
    CUSTOM3 = 19,
    CUSTOM4 = 20,
    CUSTOM5 = 21,
    CUSTOM6 = 22,
    CUSTOM7 = 23,
    CUSTOM8 = 24,
    CUSTOM9 = 25,
    CUSTOM10 = 26
};

union ButtonBitmap {
    uint32_t value;
    struct {
        unsigned CROSS     : 1;
        unsigned CIRCLE    : 1;
        unsigned SQUARE    : 1;
        unsigned TRIANGLE  : 1;
        unsigned L1        : 1;
        unsigned R1        : 1;
        unsigned L2        : 1;
        unsigned R2        : 1;
        unsigned SHARE     : 1;
        unsigned OPTIONS   : 1;
        unsigned L3        : 1;
        unsigned R3        : 1;
        unsigned UP        : 1;
        unsigned DOWN      : 1;
        unsigned LEFT      : 1;
        unsigned RIGHT     : 1;
        unsigned PSBUTTON  : 1;

        unsigned CUSTOM_1  : 1;
        unsigned CUSTOM_2  : 1;
        unsigned CUSTOM_3  : 1;
        unsigned CUSTOM_4  : 1;
        unsigned CUSTOM_5  : 1;
        unsigned CUSTOM_6  : 1;
        unsigned CUSTOM_7  : 1;
        unsigned CUSTOM_8  : 1;
        unsigned CUSTOM_9  : 1;
        unsigned CUSTOM_10 : 1;
        unsigned RESERVED  : 5;
    } button;
};

struct GamepadData {
    uint32_t timestamp;
    int16_t axes[4];
    ButtonBitmap buttons;
    uint16_t triggers[2]; // L2/R2: 0-1000 (0-100%)
} __attribute__((packed));

#ifndef STRUCT_POSE_DEFINED
#define STRUCT_POSE_DEFINED
struct Pose {
    float x;
    float y;
    float theta;
};
#endif

//odometry コマンドデータ
struct CommandPacket {
    uint8_t command;
};

extern const char* ODOMETRY_MULTICAST_GROUP;

//LANChannel
class LANChannel{
    public:
    LANChannel(uint8_t channel);
    size_t write(const uint8_t* data, size_t length);
    size_t write(const char *format,...);

    // 受信した1メッセージをキューへ入れ、read()でアプリから取り出す。
    size_t receive(const uint8_t* data, size_t length);
    size_t available();
    size_t read(uint8_t* data, size_t capacity);
    size_t read(char* data, size_t capacity);

    void configure(
        UDPSocket* socket,
        const char *ip,
        uint16_t port,
        uint8_t source_id);

    private:
        static constexpr size_t RX_MAX_PAYLOAD = LAN_MAX_PAYLOAD;
        static constexpr size_t RX_QUEUE_CAPACITY = 4;
        struct RxMessage {
            uint8_t data[RX_MAX_PAYLOAD]{};
            size_t length = 0;
            size_t offset = 0;
        };

        uint8_t channel_id;
        uint32_t sequence;
        UDPSocket* udp = nullptr;
        SocketAddress lan_destination;
        uint8_t source_id = 1;
        RxMessage rx_queue[RX_QUEUE_CAPACITY]{};
        size_t rx_head = 0;
        size_t rx_tail = 0;
        size_t rx_count = 0;
        // CAN/EventQueueスレッドのスタックを圧迫しないよう、送信バッファを
        // ローカル変数ではなくLANChannel自身に持たせる。
        uint8_t tx_buffer[LAN_HEADER_SIZE + LAN_MAX_PAYLOAD]{};
        Mutex rx_mutex;
        Mutex tx_mutex;
};

class MLRCS {
public:
    GamepadData control_data{};
    Pose current_pose = {0.0f, 0.0f, 0.0f};

    MLRCS(const char* toIP, const char* meIP);
    int init();

    //controller
    void update();
    int16_t  getAxis(Controller controller, Axis axis);
    uint16_t getTrigger(Controller controller, Trigger trigger);
    bool buttonPressed(Controller controller,Button button);
    bool buttonTriggered(Controller controller,Button button);
    bool buttonReleased(Controller controller,Button button);
    uint32_t getButtonMask();
    GamepadData getGamepadData();

    //odometry
    void multicastOdometry(float odom[3]);
    bool sendAuditMessage(const char* message);
    bool sendAuditPID(float x, float y, float yaw);
    bool sendAuditEstop(bool pressed);

    int startOdometryReceiver();
    void sendResetCommandToOdom(const char* odom_ip);
    void send_tof_correction(const char* odom_ip,int enable);
    Pose getPose();
    EthernetInterface* get_net_interface();

    LANChannel lan1{1};
    LANChannel lan2{2};
    LANChannel lan3{3};

    //下位マイコン→サーバー
    bool sat_rev(CAN& can,uint16_t can_id, uint8_t channel);

    //ERS
    void setSafetyStop(bool enable);
    bool isConnected();
    bool isSafetyStopped();
    bool isAuditEmergencyStopped();

private:
    struct CANBusEntry{
        CAN* can;
        CANManager* manager;
    };

    std::vector<CANBusEntry> canBuses;
    std::vector<CANReceiver*> canReceivers;
    const char* destinationIP;
    const uint16_t destinationPort = 4000;
    const char* myIP;
    const char *myNetMask = "255.255.255.0";
    const uint16_t receivePort = 8080;
    const uint16_t commandPort = 6000;
    Timer t_;
    Mutex dataMutex;

    EthernetInterface net;
    UDPSocket udp;
    Thread receiveThread;
    Thread watchdogThread;

    Thread odomReceiveThread;
    UDPSocket odom_socket;
    SocketAddress destination;

    uint32_t currentButtons = 0;
    uint32_t previousButtons = 0;

    bool safetyStopEnabled = true;
    bool connected = false;
    bool safetyStopped = true;
    bool auditEmergencyStop = false;

    void receive();
    void _odom_receive_task();
    void watchdog();
};

#endif
