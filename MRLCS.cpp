#include "MLRCS.hpp"
#include "CANManager.h"
#include <cstdarg>
#include <cstdio>
#include <cstring>

static constexpr uint16_t LAN_PORT = 4001;

// TOP(F767ZI)の受信確認LED。PE_10 = main.cppのled1と同じピン。
static DigitalOut sat_rx_led(PE_10, 0);
static Timeout sat_rx_led_off;

static void turn_off_sat_rx_led()
{
    sat_rx_led = 0;
}

const char* ODOMETRY_MULTICAST_GROUP = "239.0.0.1";

static_assert(sizeof(GamepadData) == 20,"GamepadData size must be 20 byte");
static_assert(sizeof(Pose) == 12,"Pose size must be 12 byte");

class CANForwarder : public CANReceiver{
public:
CANForwarder(uint16_t id,LANChannel& lan)
    :can_id(id),lan_channel(lan){}
bool handle_message(const CANMessage& msg) override{
    if(msg.id != can_id){
        return false;
    }

    // CAN ID 0x310を受信し、LAN転送処理に入ったことをLEDで表示する。
    // Timeoutで100ms後に消灯するため、受信のたびに短く点滅する。
    sat_rx_led = 1;
    sat_rx_led_off.detach();
    sat_rx_led_off.attach(&turn_off_sat_rx_led, 0.1f);

    lan_channel.write(
        reinterpret_cast<const uint8_t*>(msg.data),
        msg.len
    );
    return true;
}
    private:
    uint16_t can_id;
    LANChannel& lan_channel;
};


MLRCS::MLRCS(const char* toIP, const char* meIP)
    : destinationIP(toIP), myIP(meIP) {
    }

int MLRCS::init(){
    net.set_dhcp(false);//ネットワーク設定
    if(net.set_network(myIP, myNetMask, "") != 0){
        printf("NetWorl_Setting_Error\n");
        return -1;
    }


    if (net.connect() != 0){
        printf("network connection Error\n");
        return -1;
    } else {
        printf("network connection success\n");
    }

    if(udp.open(&net) != 0){
        printf("UDP_Opne_Error\n");
        net.disconnect();
        return -1;
    }

    if(udp.bind(receivePort) != 0){
        printf("UDP_Bind_Error\n");
        udp.close();
        net.disconnect();
        return -1;
    }

    lan1.configure(&udp,destinationIP,LAN_PORT,1);
    lan2.configure(&udp,destinationIP,LAN_PORT,2);
    lan3.configure(&udp,destinationIP,LAN_PORT,3);

    destination.set_ip_address(destinationIP);
    destination.set_port(destinationPort);

    dataMutex.lock();
    connected = false;
    safetyStopped = true;
    memset(&control_data, 0 ,sizeof(GamepadData));
    currentButtons = 0;
    previousButtons = 0;
    dataMutex.unlock();

    t_.start();

    if(receiveThread.start(callback(this, &MLRCS::receive)) != osOK){
        printf("Receive_Thread_Error");
        udp.close();
        net.disconnect();
        return -1;
    }
    // PING/PONGと操作パケットを遅延させないよう、UDP受信を高優先度で処理する。
    receiveThread.set_priority(osPriorityHigh);
    if(watchdogThread.start(callback(this,&MLRCS::watchdog)) != osOK){
        printf("Watchdog_Thread_Error\n");
        udp.close();
        net.disconnect();
        return -1;
    }
    return 1;
}

void MLRCS::update(){
    dataMutex.lock();
    previousButtons = currentButtons;
    currentButtons = control_data.buttons.value;
    dataMutex.unlock();
}

bool MLRCS::buttonPressed(Controller controller, Button button) {
    uint32_t mask = 1UL << static_cast<uint8_t>(button);

    dataMutex.lock();
    bool result = (currentButtons & mask) != 0;
    dataMutex.unlock();
    return result;
}

bool MLRCS::buttonTriggered(Controller controller, Button button) {
    uint32_t mask = 1UL << static_cast<uint8_t>(button);
    dataMutex.lock();
    bool result = (currentButtons & mask) && !(previousButtons & mask);
    dataMutex.unlock();

    return result;
}

bool MLRCS::buttonReleased(Controller controller, Button button) {
    uint32_t mask = 1UL << static_cast<uint8_t>(button);

    dataMutex.lock();
    bool result = !(currentButtons & mask) && (previousButtons & mask);
    dataMutex.unlock();
    return result;
}

void MLRCS::multicastOdometry(float odom[3]) {
    char buffer[13];
    buffer[0] = PacketType::ODOMETRY_DATA;
    memcpy(buffer + 1, odom, sizeof(float) * 3);

    SocketAddress multicast_addr;
    multicast_addr.set_ip_address(ODOMETRY_MULTICAST_GROUP);
    multicast_addr.set_port(destinationPort);

    udp.sendto(multicast_addr, buffer, sizeof(buffer));
}

bool MLRCS::sendAuditMessage(const char* message) {
    if (message == nullptr || message[0] == '\0') return false;
    SocketAddress addr;
    addr.set_ip_address(destinationIP);
    addr.set_port(4002);
    const size_t length = strlen(message);
    return udp.sendto(addr, message, length) == static_cast<int>(length);
}

bool MLRCS::sendAuditPID(float x, float y, float yaw) {
    char payload[96];
    const int length = snprintf(payload, sizeof(payload), "PID,%.3f,%.3f,%.3f", x, y, yaw);
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(payload)) return false;
    return sendAuditMessage(payload);
}

bool MLRCS::sendAuditEstop(bool pressed) {
    return sendAuditMessage(pressed ? "ESTOP,1" : "ESTOP,0");
}
void MLRCS::sendResetCommandToOdom(const char* odom_ip) {
    CommandPacket packet;
    packet.command = 1;

    SocketAddress addr;
    addr.set_ip_address(odom_ip);
    addr.set_port(commandPort);

    udp.sendto(addr, &packet, sizeof(packet));
}

void MLRCS::send_tof_correction(const char* odom_ip,int enable) {
    CommandPacket packet;
    packet.command = enable;

    SocketAddress addr;
    addr.set_ip_address(odom_ip);
    addr.set_port(commandPort);

    udp.sendto(addr, &packet, sizeof(packet));
}

int MLRCS::startOdometryReceiver() {
    if (net.get_connection_status() != NSAPI_STATUS_GLOBAL_UP) {
        printf("Error: Network not connected\n");
        return -1;
    }
    return odomReceiveThread.start(callback(this, &MLRCS::_odom_receive_task));
}

void MLRCS::_odom_receive_task() {

    if(odom_socket.open(&net) != 0){
        printf("Odometry UPD_NOT_OPEN\n");
        return;
    }
    if(odom_socket.bind(destinationPort) != 0){
        printf("Odometry UDP_Bind_error\n");
        odom_socket.close();
        return;
    }

    if(odom_socket.join_multicast_group(SocketAddress(ODOMETRY_MULTICAST_GROUP)) !=0) {
        printf("Multicast_setting_error\n");
        odom_socket.close();
        return;
    }

    char buffer[13];
    SocketAddress sender;

    while(true) {
        auto result = odom_socket.recvfrom(&sender, buffer, sizeof(buffer));

        if (result == 13 && buffer[0] == PacketType::ODOMETRY_DATA) {
            dataMutex.lock();
            memcpy(&current_pose, buffer + 1, sizeof(Pose));
            dataMutex.unlock();
        }
    }
}

EthernetInterface* MLRCS::get_net_interface() {
    return &net;
}

void MLRCS::receive() {

    SocketAddress source;
    char buffer[LAN_MAX_PAYLOAD + 2];

    while (true){
        int result = udp.recvfrom(&source, buffer, sizeof(buffer));

        if (result > 0){
            uint8_t type = buffer[0];

            if (type == PacketType::GAMEPAD_DATA &&
                (result == sizeof(GamepadData) + 1 || result == 17)) {
                dataMutex.lock();
                if (result == sizeof(GamepadData) + 1) {
                    memcpy(&control_data, buffer + 1, sizeof(GamepadData));
                } else {
                    // 旧形式（L2/R2の割合なし）との互換性を維持する。
                    memset(&control_data, 0, sizeof(GamepadData));
                    memcpy(&control_data, buffer + 1, 16);
                }
                t_.reset();
                connected = true;
                safetyStopped = false;
                dataMutex.unlock();
            }
            else if (type == PacketType::SERIAL_TX && result > 2) {
                const uint8_t channel_id = static_cast<uint8_t>(buffer[1]);
                const uint8_t* payload = reinterpret_cast<const uint8_t*>(buffer + 2);
                const size_t payload_length = static_cast<size_t>(result - 2);
                if (channel_id == 1) {
                    lan1.receive(payload, payload_length);
                }
            }
            else if (type == PacketType::ROBOT_COMMAND && result > 1) {
                // 監査UIからの非常停止・解除。許可した命令だけを受ける。
                char command[LAN_MAX_PAYLOAD + 1] = {};
                size_t length = static_cast<size_t>(result - 1);
                if (length > LAN_MAX_PAYLOAD) length = LAN_MAX_PAYLOAD;
                memcpy(command, buffer + 1, length);
                command[length] = '\0';

                if (strstr(command, "CMD_ESTOP") != nullptr) {
                    dataMutex.lock();
                    auditEmergencyStop = true;
                    dataMutex.unlock();
                    printf("[AUDIT UI] CMD_ESTOP received\n");
                    sendAuditEstop(true);
                } else if (strstr(command, "CMD_CLEAR_ESTOP") != nullptr) {
                    dataMutex.lock();
                    auditEmergencyStop = false;
                    dataMutex.unlock();
                    printf("[AUDIT UI] CMD_CLEAR_ESTOP received\n");
                    sendAuditEstop(false);
                }
            }
            else if (type == PacketType::PING && result == 9) {
                buffer[0] = PacketType::PONG;
                // Reply to the sender address and port of the ping packet.
                udp.sendto(source, buffer, result);
            }
        }
    }
}

int16_t MLRCS::getAxis(Controller controller,Axis axis){
    dataMutex.lock();
    int16_t value = control_data.axes[static_cast<uint8_t>(axis)];
    dataMutex.unlock();
    return value;
}

uint16_t MLRCS::getTrigger(Controller controller, Trigger trigger){
    dataMutex.lock();
    uint16_t value = control_data.triggers[static_cast<uint8_t>(trigger)];
    dataMutex.unlock();
    return value;
}

void MLRCS::setSafetyStop(bool enable){
    dataMutex.lock();
    safetyStopEnabled = enable;

    if(!enable){
        safetyStopped = false;
    }else if(! connected){
        safetyStopped = true;
    }
    dataMutex.unlock();
}

bool MLRCS::isConnected(){
    dataMutex.lock();
    bool state = connected;
    dataMutex.unlock();
    return state;
}

bool MLRCS::isSafetyStopped() {
    dataMutex.lock();
    bool state = safetyStopped;
    dataMutex.unlock();
    return state;
}

bool MLRCS::isAuditEmergencyStopped() {
    dataMutex.lock();
    bool state = auditEmergencyStop;
    dataMutex.unlock();
    return state;
}

void MLRCS::watchdog(){
    while(true){
        ThisThread::sleep_for(10);
        dataMutex.lock();
        if(t_.read_ms() > 100){
            connected = false;
            if(safetyStopEnabled){
                safetyStopped = true;
            }
            memset(&control_data,0,sizeof(GamepadData));
            t_.reset();
        }
        dataMutex.unlock();
    }
}

uint32_t MLRCS::getButtonMask(){
    dataMutex.lock();
    uint32_t value = control_data.buttons.value;
    dataMutex.unlock();
    return value;
}

GamepadData MLRCS::getGamepadData(){
    dataMutex.lock();
    GamepadData data = control_data;
    dataMutex.unlock();
    return data;
}

Pose MLRCS::getPose(){
    dataMutex.lock();
    Pose pose = current_pose;
    dataMutex.unlock();
    return pose;
}

bool MLRCS::sat_rev(CAN& can,uint16_t can_id, uint8_t channel){
    //転送先LANチャンネルを選択
    LANChannel* lan = nullptr;
    switch(channel){
        case 1: lan = &lan1;break;
        case 2: lan = &lan2;break;
        case 3: lan = &lan3;break;
        default: return false;
    }
    //既存のCANManagerを検索
    CANManager* manager = nullptr;
    for(auto& bus : canBuses){
        if(bus.can ==&can){
            manager = bus.manager;
            break;
        }
    }
    //managerが見つからなかったら新規作成
    if(manager == nullptr){
        manager = new CANManager(can);
        canBuses.push_back({
            &can,
            manager
        });
    }
    //CAN IDに対応する転送処理を登録
    CANForwarder* receiver = new CANForwarder(can_id,*lan);

    manager ->add_receiver(receiver);
    canReceivers.push_back(receiver);
    return true;
}



LANChannel::LANChannel(uint8_t channel):channel_id(channel),sequence(0){}

size_t LANChannel::receive(const uint8_t* data, size_t length) {
    if (data == nullptr || length == 0 || length > RX_MAX_PAYLOAD) {
        return 0;
    }

    rx_mutex.lock();
    if (rx_count == RX_QUEUE_CAPACITY) {
        rx_queue[rx_tail].length = 0;
        rx_queue[rx_tail].offset = 0;
        rx_tail = (rx_tail + 1) % RX_QUEUE_CAPACITY;
        rx_count--;
    }

    RxMessage& message = rx_queue[rx_head];
    memcpy(message.data, data, length);
    message.length = length;
    message.offset = 0;
    rx_head = (rx_head + 1) % RX_QUEUE_CAPACITY;
    rx_count++;
    rx_mutex.unlock();
    return length;
}

size_t LANChannel::available() {
    rx_mutex.lock();
    size_t length = 0;
    if (rx_count > 0) {
        const RxMessage& message = rx_queue[rx_tail];
        length = message.length - message.offset;
    }
    rx_mutex.unlock();
    return length;
}

size_t LANChannel::read(uint8_t* data, size_t capacity) {
    if (data == nullptr || capacity == 0) {
        return 0;
    }

    rx_mutex.lock();
    if (rx_count == 0) {
        rx_mutex.unlock();
        return 0;
    }

    RxMessage& message = rx_queue[rx_tail];
    const size_t remaining = message.length - message.offset;
    const size_t length = capacity < remaining ? capacity : remaining;
    memcpy(data, message.data + message.offset, length);
    message.offset += length;
    if (message.offset == message.length) {
        message.length = 0;
        message.offset = 0;
        rx_tail = (rx_tail + 1) % RX_QUEUE_CAPACITY;
        rx_count--;
    }
    rx_mutex.unlock();
    return length;
}

size_t LANChannel::read(char* data, size_t capacity) {
    return read(reinterpret_cast<uint8_t*>(data), capacity);
}

void LANChannel::configure(UDPSocket * socket,const char* ip,uint16_t port,uint8_t source){
    udp = socket;
    lan_destination.set_ip_address(ip);
    lan_destination.set_port(port);
    source_id = source;
}


size_t LANChannel::write(
    const uint8_t* data,
    size_t length
) {
    if (udp == nullptr || data == nullptr) {
        return 0;
    }

    if (length == 0 || length > LAN_MAX_PAYLOAD) {
        return 0;
    }

    tx_mutex.lock();
    uint8_t *buffer = tx_buffer;

    // Magic
    buffer[0] = 'R';
    buffer[1] = 'L';
    buffer[2] = 'A';
    buffer[3] = 'N';

    // Header
    buffer[4] = 1;
    buffer[5] = channel_id;
    buffer[6] = source_id;
    buffer[7] = 0;

    // Sequence (Big Endian)
    uint32_t seq = sequence++;

    buffer[8]  = (seq >> 24) & 0xFF;
    buffer[9]  = (seq >> 16) & 0xFF;
    buffer[10] = (seq >> 8) & 0xFF;
    buffer[11] = seq & 0xFF;

    // Payload Length (Big Endian)
    buffer[12] = (length >> 8) & 0xFF;
    buffer[13] = length & 0xFF;

    // Payload
    memcpy(buffer + LAN_HEADER_SIZE, data, length);

    // UDP Send
    int result = udp->sendto(
        lan_destination,
        buffer,
        LAN_HEADER_SIZE + length
    );
    tx_mutex.unlock();

    if (result != LAN_HEADER_SIZE + length) {
        return 0;
    }

    return length;
}


// Formatted write
size_t LANChannel::write(const char* format, ...) {
    if (format == nullptr) {
        return 0;
    }

    char buffer[LAN_MAX_PAYLOAD + 1];

    va_list args;
    va_start(args, format);

    int length = vsnprintf(
        buffer,
        sizeof(buffer),
        format,
        args
    );

    va_end(args);

    if (length <= 0) {
        return 0;
    }

    if (length > LAN_MAX_PAYLOAD) {
        length = LAN_MAX_PAYLOAD;
    }

    return write(
        reinterpret_cast<const uint8_t*>(buffer),
        length
    );
}
