#include "control_commands.hpp"
#include "components/protocol/frame_codec.hpp"
#include "components/protocol/message_ids.hpp"
#include "components/protocol/stream_decoder.hpp"
#include "components/protocol/stream_encoder.hpp"
#include "components/protocol/wire_messages.hpp"

#include <algorithm>
#include <array>
#include <csignal>
#include <glob.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <string_view>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace {

using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }

enum class Watch { off, motors, all };
Watch watch = Watch::off;


std::uint64_t nowMs() noexcept {
    static const auto start = Clock::now();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now() - start).count());
}

const char* decodeStatusName(protocol::StreamDecodeStatus status) noexcept {
    switch(status){
        case protocol::StreamDecodeStatus::crc_mismatch: return "CRC";
        case protocol::StreamDecodeStatus::cobs_error: return "COBS";
        case protocol::StreamDecodeStatus::invalid_frame: return "FRAME";
        case protocol::StreamDecodeStatus::frame_too_long: return "TOO_LONG";
        default: return "UNKNOWN";
    }
}

int openSerial(const char* path) {
    const int fd = ::open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if(fd < 0){
        std::perror("open serial");
        return -1;
    }

    termios tty{};
    if(tcgetattr(fd, &tty) != 0){
        std::perror("tcgetattr");
        ::close(fd);
        return -1;
    }
    cfmakeraw(&tty);
    cfsetspeed(&tty, B115200); // USB CDC 忽略波特率，保留标准配置便于兼容性。
    tty.c_cflag |= CLOCAL | CREAD | HUPCL;
#ifdef CRTSCTS
    tty.c_cflag &= ~CRTSCTS;
#endif
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if(tcsetattr(fd, TCSANOW, &tty) != 0){
        std::perror("tcsetattr");
        ::close(fd);
        return -1;
    }
    // 清掉枚举/上一次运行残留的半帧，避免测试一启动就报告一次假 COBS 错误。
    (void)tcflush(fd, TCIOFLUSH);
#if defined(TIOCMBIS) && defined(TIOCM_DTR)
    int modem_bits = TIOCM_DTR;
    (void)ioctl(fd, TIOCMBIS, &modem_bits);
#endif
    return fd;
}

bool writeAll(int fd, const std::uint8_t* data, std::size_t size) {
    const auto deadline = Clock::now() + std::chrono::milliseconds(20);
    std::size_t offset = 0;
    while (offset < size) {
        if (Clock::now() >= deadline) { errno = ETIMEDOUT; return false; }
        const ssize_t written = ::write(fd, data + offset, size - offset);
        if (written > 0) { offset += static_cast<std::size_t>(written); continue; }
        if (written < 0 && errno == EINTR) continue;
        if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - Clock::now()).count();
            pollfd pfd{fd, POLLOUT, 0};
            const int result = ::poll(&pfd, 1, static_cast<int>(std::max(remaining, 0LL)) + 1);
            if (result < 0 && errno == EINTR) continue;
            if (result <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
            continue;
        }
        return false;
    }
    return true;
}

void printHelp() {
    std::puts(R"HELP(
命令输入后按回车；有效目标自动以约 1000 Hz 重发：
  chassis <vx> <vy> <omega>            底盘速度，m/s、m/s、rad/s
  joint1 <pos> <vel> <kp> <kd> <tor>   DM4310 MIT 控制，单位 rad、rad/s、Nm
  joint2 <pos> <vel> <kp> <kd> <tor>   RS01 MIT 控制，单位 rad、rad/s、Nm
  joint3 <pos> <vel> <kp> <kd> <tor>   RS05 MIT 控制，单位 rad、rad/s、Nm
  v <vx> <vy> <omega>                 chassis 的兼容别名
  wheel <lf|rf|rb|lb> <torque>         单轮力矩，Nm（切换到底盘单轮测试）
  pos <电机> <pos> <kp> <kd>          关节位置，rad（MIT，速度/前馈为 0）
  vel <电机> <vel> <kd>               关节速度，rad/s（MIT，kp=0）
  torque <电机> <torque>              力矩，Nm（关节 MIT，kp=kd=0）
  mit <电机> <pos> <vel> <kp> <kd> <torque>
  arm <dm_pos> <rs01_pos> <rs05_pos> <kp> <kd>  三关节位置目标
  stop [all|chassis|arm|电机]         零命令；默认全部，关节不保持位置
  status                             显示目标、7 个电机最近遥测和链路统计
  watch off|motors|all                自动打印遥测（默认 off）
  h / help                           帮助
  q / quit / Ctrl+C / Ctrl+D          发送全部零命令并退出

电机: lf=左前(0), rf=右前(1), rb=右后(2), lb=左后(3)
      dm4310=joint1(4), rs01=joint2(5), rs05=joint3(6)
底盘 +X 向前、+Y 向左、+omega 逆时针；关节角度以电机当前零点为准。
单轮测试与底盘速度互斥；重新输入 chassis（或 v）后最多等 100 ms 交还速度环。
stop 是零力矩/零增益，不是电机失能或机械制动；重力负载需支撑。
)HELP");
}

void listPorts() {
    bool found = false;
    for (const char* pattern : {"/dev/cu.usbmodem*", "/dev/cu.usbserial*",
                                "/dev/serial/by-id/*", "/dev/ttyACM*", "/dev/ttyUSB*"}) {
        glob_t paths{};
        if (::glob(pattern, 0, nullptr, &paths) == 0) {
            for (std::size_t i = 0; i < paths.gl_pathc; ++i) {
                std::puts(paths.gl_pathv[i]); found = true;
            }
        }
        ::globfree(&paths);
    }
    if (!found) std::puts("未找到 USB 串口，请连接 STM32 的 USB CDC 接口。");
    std::puts("选择 RCCS_Slave CDC 对应端口；CMSIS-DAP/ST-Link 调试器串口不是协议接口。");
}

struct RxTiming {
    std::uint64_t count{0U};
    std::uint64_t first_ms{0U};
    std::uint64_t last_ms{0U};
    std::uint32_t expected_period_ms{0U};

    std::uint64_t period_ms{0U};
    double rate_hz{0.0};
    double average_hz{0.0};
    long long jitter_ms{0};

    void update(std::uint64_t timestamp_ms) {
        ++count;
        if(count == 1U){
            first_ms = timestamp_ms;
            last_ms = timestamp_ms;
            return;
        }

        period_ms = timestamp_ms - last_ms;
        last_ms = timestamp_ms;
        rate_hz = period_ms == 0U
            ? 0.0
            : 1000.0 / static_cast<double>(period_ms);
        const std::uint64_t elapsed_ms = timestamp_ms - first_ms;
        average_hz = elapsed_ms == 0U
            ? 0.0
            : 1000.0 * static_cast<double>(count - 1U) /
              static_cast<double>(elapsed_ms);
        jitter_ms = static_cast<long long>(period_ms) -
                    static_cast<long long>(expected_period_ms);
    }

    void printPrefix(const char* name) const {
        std::printf("HOST_RX %s rx_t_ms=%llu count=%llu",
                    name,
                    static_cast<unsigned long long>(last_ms),
                    static_cast<unsigned long long>(count));
        if(count == 1U){
            std::printf(" period_ms=NA delay_ms=NA rate_hz=NA avg_hz=NA jitter_ms=NA");
            return;
        }
        std::printf(" period_ms=%llu delay_ms=%llu rate_hz=%.2f avg_hz=%.2f jitter_ms=%lld",
                    static_cast<unsigned long long>(period_ms),
                    static_cast<unsigned long long>(period_ms),
                    rate_hz,
                    average_hz,
                    jitter_ms);
    }
};

RxTiming laser_timing{0U, 0U, 0U, 20U};
RxTiming imu_timing{0U, 0U, 0U, 5U};
RxTiming link_timing{0U, 0U, 0U, 500U};

std::array<RxTiming, protocol::motor_count> motor_timing = [] {
    std::array<RxTiming, protocol::motor_count> result{};
    for (auto& timing : result) timing.expected_period_ms = 10;
    return result;
}();
std::array<protocol::MotorStateWire, protocol::motor_count> motor_states{};
protocol::LinkStatsWire last_link_stats{};

// 一次写入一组完整帧；复用固件的 packed payload、CRC 和 COBS 编码。
template<protocol::WireMessage Wire>
bool appendWire(std::uint8_t* batch,
                std::size_t capacity,
                std::size_t& used,
                protocol::MessageId id,
                const Wire& wire) {
    std::array<std::uint8_t, sizeof(Wire)> payload{};
    std::size_t written = 0;
    protocol::StreamEncoder encoder;
    if (!protocol::encode(wire, payload.data(), payload.size(), written) ||
        encoder.encodeFrame(static_cast<std::uint8_t>(id), payload.data(), written) !=
            protocol::StreamEncodeStatus::ok) return false;
    if (used > capacity || encoder.wireSize() > capacity - used) return false;
    std::memcpy(batch + used, encoder.wire(), encoder.wireSize());
    used += encoder.wireSize();
    return true;
}

bool sendControl(int fd, host_test::ControlState& state) {
    std::array<std::uint8_t, 512> batch{};
    std::size_t used = 0;
    if (!protocol::isSane(state.chassis) ||
        !appendWire(batch.data(), batch.size(), used,
                    protocol::MessageId::chassis_vel_cmd, state.chassis)) return false;
    for (std::size_t i = 0; i < host_test::motors.size(); ++i) {
        if (i < 4 && !state.wheel_direct && !state.release_wheels) continue;
        if (!host_test::inRange(state.commands[i], host_test::motors[i]) ||
            !appendWire(batch.data(), batch.size(), used,
                        host_test::motors[i].message, state.commands[i])) return false;
    }
    if (!writeAll(fd, batch.data(), used)) return false;
    state.release_wheels = false;
    return true;
}

void printTargets(const host_test::ControlState& state) {
    std::printf("TARGET chassis=%s vx=%.4f vy=%.4f omega=%.4f (1000 Hz)\n",
                state.wheel_direct ? "wheel-torque" : "velocity",
                static_cast<double>(state.chassis.vx_m_s), static_cast<double>(state.chassis.vy_m_s),
                static_cast<double>(state.chassis.omega_rad_s));
    for (std::size_t i = 0; i < host_test::motors.size(); ++i) {
        if (i < 4 && !state.wheel_direct) continue;
        const auto cmd = state.commands[i];
        std::printf("  %-6s slot=%u id=0x%02X pos=%.4f vel=%.4f kp=%.3f kd=%.3f torque=%.4f\n",
                    host_test::motors[i].name, static_cast<unsigned>(cmd.motor_slot),
                    static_cast<unsigned>(host_test::motors[i].message),
                    static_cast<double>(cmd.pos_rad), static_cast<double>(cmd.vel_rad_s),
                    static_cast<double>(cmd.kp), static_cast<double>(cmd.kd),
                    static_cast<double>(cmd.torque_nm));
    }
}

void printMotor(std::size_t i) {
    const auto value = motor_states[i];
    const auto& timing = motor_timing[i];
    std::printf("MOTOR %-6s slot=%zu pos=%.5f vel=%.5f torque=%.4f temp=%.1f fault=0x%08lX "
                "rx_age_ms=%llu frames=%llu avg_hz=%.1f\n",
                host_test::motors[i].name, i, static_cast<double>(value.pos_rad),
                static_cast<double>(value.vel_rad_s), static_cast<double>(value.torque_nm),
                static_cast<double>(value.temperature_c), static_cast<unsigned long>(value.fault_code),
                static_cast<unsigned long long>(nowMs() - timing.last_ms),
                static_cast<unsigned long long>(timing.count), timing.average_hz);
}

void printStatus(const host_test::ControlState& state) {
    printTargets(state);
    for (std::size_t i = 0; i < motor_states.size(); ++i) {
        if (motor_timing[i].count) printMotor(i);
        else std::printf("MOTOR %-6s slot=%zu NO_TELEMETRY\n", host_test::motors[i].name, i);
    }
    if (link_timing.count) {
        const auto value = last_link_stats;
        std::printf("LINK_STATS crc=%u cobs=%u long=%u unknown=%u length=%u field=%u route=%u drop=%u\n",
                    value.crc_error, value.cobs_error, value.frame_too_long, value.unknown_id,
                    value.bad_length, value.bad_field, value.route_miss, value.tx_dropped);
    } else std::puts("LINK_STATS NO_TELEMETRY");
    std::puts("rx_age_ms 是 USB 帧接收年龄；当前协议不带 CAN 采样时间，不能据此判定电机在线。");
}

void printRx(const protocol::FrameView& frame) {
    const auto id = static_cast<protocol::MessageId>(frame.message_id);
    const auto timestamp = nowMs();

    switch(id){
        case protocol::MessageId::laser_distance: {
            protocol::LaserDistanceWire value{};
            const bool ok = protocol::parse(frame.payload, frame.payload_size, value);
            laser_timing.update(timestamp);
            if (ok && (watch != Watch::all || laser_timing.count % 10 != 1)) break;
            laser_timing.printPrefix("LASER");
            std::printf(" id=0x%02X CHECK=%s",
                        static_cast<unsigned>(frame.message_id),
                        ok ? "OK" : "BAD_LENGTH");
            if(ok){
                std::printf(" distance_mm=%lu", static_cast<unsigned long>(value.distance_mm));
            }
            std::printf("\n");
            break;
        }
        case protocol::MessageId::imu_state: {
            protocol::ImuStateWire value{};
            const bool length_ok = protocol::parse(frame.payload, frame.payload_size, value);
            const bool field_ok = length_ok && protocol::isFiniteValue(value.accel_x_m_s2) &&
                protocol::isFiniteValue(value.accel_y_m_s2) && protocol::isFiniteValue(value.accel_z_m_s2) &&
                protocol::isFiniteValue(value.gyro_x_rad_s) && protocol::isFiniteValue(value.gyro_y_rad_s) &&
                protocol::isFiniteValue(value.gyro_z_rad_s);
            imu_timing.update(timestamp);
            if(field_ok && (watch != Watch::all || (imu_timing.count % 40U) != 1U)){
                break;
            }
            imu_timing.printPrefix("IMU");
            std::printf(" id=0x%02X CHECK=%s",
                        static_cast<unsigned>(frame.message_id),
                        field_ok ? "OK" : (length_ok ? "BAD_FIELD" : "BAD_LENGTH"));
            if(length_ok){
                std::printf(" accel=(%.5f,%.5f,%.5f) gyro=(%.5f,%.5f,%.5f) fault=0x%08lX",
                            static_cast<double>(value.accel_x_m_s2), static_cast<double>(value.accel_y_m_s2),
                            static_cast<double>(value.accel_z_m_s2), static_cast<double>(value.gyro_x_rad_s),
                            static_cast<double>(value.gyro_y_rad_s), static_cast<double>(value.gyro_z_rad_s),
                            static_cast<unsigned long>(value.fault_code));
            }
            std::printf("\n");
            break;
        }
        case protocol::MessageId::link_stats: {
            protocol::LinkStatsWire value{};
            const bool ok = protocol::parse(frame.payload, frame.payload_size, value);
            if (ok) {
                link_timing.update(timestamp);
                const bool changed = std::memcmp(&value, &last_link_stats, sizeof(value)) != 0;
                last_link_stats = value;
                if (watch == Watch::off && !changed) break;
            }
            link_timing.printPrefix("LINK_STATS");
            std::printf(" id=0x%02X CHECK=%s",
                        static_cast<unsigned>(frame.message_id),
                        ok ? "OK" : "BAD_LENGTH");
            if(ok){
                std::printf(" crc=%u cobs=%u long=%u unknown=%u length=%u field=%u route=%u drop=%u",
                            static_cast<unsigned>(value.crc_error),
                            static_cast<unsigned>(value.cobs_error),
                            static_cast<unsigned>(value.frame_too_long),
                            static_cast<unsigned>(value.unknown_id),
                            static_cast<unsigned>(value.bad_length),
                            static_cast<unsigned>(value.bad_field),
                            static_cast<unsigned>(value.route_miss),
                            static_cast<unsigned>(value.tx_dropped));
            }
            std::printf("\n");
            break;
        }
        case protocol::MessageId::motor_state: {
            protocol::MotorStateWire value{};
            const bool ok = protocol::parse(frame.payload, frame.payload_size, value);
            if (!ok || !protocol::isValidMotorSlot(value.motor_slot) ||
                !std::isfinite(value.pos_rad) || !std::isfinite(value.vel_rad_s) ||
                !std::isfinite(value.torque_nm) || !std::isfinite(value.temperature_c)) {
                std::printf("HOST_RX MOTOR CHECK=%s\n", ok ? "BAD_FIELD" : "BAD_LENGTH");
                break;
            }
            const auto index = static_cast<std::size_t>(value.motor_slot);
            const bool fault_changed = value.fault_code != motor_states[index].fault_code;
            motor_states[index] = value;
            motor_timing[index].update(timestamp);
            if (fault_changed || (watch != Watch::off && motor_timing[index].count % 25 == 1)) {
                printMotor(index);
            }
            break;
        }
        default:
            std::printf("HOST_RX t=%llu id=0x%02X unknown CHECK=BAD_ID\n",
                        static_cast<unsigned long long>(timestamp),
                        static_cast<unsigned>(frame.message_id));
            break;
    }
    std::fflush(stdout);
}

bool processSerial(int fd, protocol::StreamDecoder& decoder) {
    std::uint8_t bytes[256]{};
    // 每次最多读 4 KiB，避免持续遥测饿死 1000 Hz 命令发送。
    for (unsigned pass = 0; pass < 16; ++pass) {
        const ssize_t count = ::read(fd, bytes, sizeof(bytes));
        if(count > 0){
            for(ssize_t i = 0; i < count; ++i){
                protocol::FrameView frame{};
                const auto status = decoder.pushByte(bytes[i], frame);
                if(status == protocol::StreamDecodeStatus::frame_ready){
                    printRx(frame);
                } else if(status == protocol::StreamDecodeStatus::crc_mismatch ||
                          status == protocol::StreamDecodeStatus::cobs_error ||
                          status == protocol::StreamDecodeStatus::invalid_frame ||
                          status == protocol::StreamDecodeStatus::frame_too_long){
                    std::printf("HOST_RX t=%llu CHECK=BAD_%s\n",
                        static_cast<unsigned long long>(nowMs()),
                                decodeStatusName(status));
                }
            }
            continue;
        }
        if(count < 0 && errno == EINTR){
            continue;
        }
        if(count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)){
            return true;
        }
        if(count == 0){
            return true;
        }
        std::perror("read serial");
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--list") { listPorts(); return 0; }
    if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h")) {
        std::printf("usage: %s <USB CDC port> | --list | --help\n", argv[0]);
        printHelp(); return 0;
    }
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s /dev/cu.usbmodemXXXX | --list | --help\n", argv[0]);
        return 2;
    }
    // Ctrl+C / SIGTERM 仅置标志，正常循环负责发送停止帧和释放串口。
    struct sigaction action{};
    action.sa_handler = onSignal;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
    std::signal(SIGPIPE, SIG_IGN);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    const int fd = openSerial(argv[1]);
    if (fd < 0) return 1;

    std::printf("opened %s; USB CDC control started, all targets zero\n", argv[1]);
    printHelp();
    host_test::ControlState state;
    protocol::StreamDecoder decoder;
    constexpr auto tx_period = std::chrono::microseconds(1000);
    auto next_tx = Clock::now();
    bool running = true;
    bool link_ok = true;
    bool failed = false;
    std::string line;
    bool discard_line = false;
    while (running && !interrupted) {
        const auto now = Clock::now();
        if (now >= next_tx) {
            if (!sendControl(fd, state)) {
                std::perror("HOST_TX write failed");
                failed = true; break;
            }
            // 使用绝对时间点保持长期平均频率；若本轮发送/调度超时，跳过错过的
            // 周期，避免连续补发造成 USB 突发流量。
            const auto sent_at = Clock::now();
            do {
                next_tx += tx_period;
            } while (next_tx <= sent_at);
        }

        pollfd fds[2]{{fd, POLLIN, 0}, {STDIN_FILENO, POLLIN, 0}};
        const auto remaining_us = std::chrono::duration_cast<std::chrono::microseconds>(
            next_tx - Clock::now()).count();
        const auto timeout_ms = remaining_us <= 0
            ? 0LL
            : (remaining_us + 999LL) / 1000LL;
        const int result = ::poll(fds, 2, static_cast<int>(timeout_ms));
        if (result < 0) {
            if (errno == EINTR) continue;
            std::perror("poll"); failed = true; break;
        }
        if (interrupted) break;
        if ((fds[0].revents & POLLIN) && !processSerial(fd, decoder)) {
            failed = true; link_ok = false; break;
        }
        if (fds[0].revents & (POLLHUP | POLLERR | POLLNVAL)) {
            std::fprintf(stderr, "USB disconnected; stopping control session\n");
            failed = true; link_ok = false; break;
        }
        if (fds[1].revents & (POLLERR | POLLNVAL)) {
            std::fprintf(stderr, "stdin unavailable\n"); failed = true; break;
        }
        if (fds[1].revents & (POLLIN | POLLHUP)) {
            // 不用 fgets：管道只到达半行时也不能阻塞周期发送。
            char bytes[256];
            const ssize_t count = ::read(STDIN_FILENO, bytes, sizeof(bytes));
            if (count == 0) { running = false; continue; }
            if (count < 0) {
                if (errno == EINTR || errno == EAGAIN) continue;
                std::perror("read stdin"); failed = true; break;
            }
            for (ssize_t i = 0; i < count && running; ++i) {
                if (bytes[i] != '\n') {
                    if (!discard_line) {
                        if (line.size() < 512) line += bytes[i];
                        else { discard_line = true; line.clear(); }
                    }
                    continue;
                }
                if (discard_line) {
                    std::puts("ERROR: command too long; ignored"); discard_line = false; continue;
                }
                std::string error;
                const auto command = host_test::processCommand(line, state, error);
                line.clear();
                switch (command) {
                    case host_test::Action::changed:
                        printTargets(state); next_tx = Clock::now(); break;
                    case host_test::Action::help: printHelp(); break;
                    case host_test::Action::status: printStatus(state); break;
                    case host_test::Action::quit: running = false; break;
                    case host_test::Action::watch_off: watch = Watch::off; break;
                    case host_test::Action::watch_motors: watch = Watch::motors; break;
                    case host_test::Action::watch_all: watch = Watch::all; break;
                    case host_test::Action::error: std::printf("ERROR: %s\n", error.c_str()); break;
                    case host_test::Action::none: break;
                }
            }
        }
    }
    state.stopAll();
    if (link_ok) {
        // 有界重发，覆盖正常退出 / EOF / 信号；USB 已断开时依靠固件 100 ms 超时。
        for (unsigned i = 0; i < 3; ++i) {
            if (!sendControl(fd, state)) {
                std::fprintf(stderr, "zero command write failed; firmware command timeout is 100 ms\n");
                failed = true; break;
            }
            (void)::poll(nullptr, 0, 20);
        }
    }
    ::close(fd);
    return failed ? 1 : 0;
}
