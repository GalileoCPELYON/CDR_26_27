// The motor board on a PC (ADR-051): lib/core, unchanged, ticks at 1 kHz on the
// simulated robot of the scenario tests (host/model), its robot bus is a
// SocketCAN interface and its console is stdin/stdout. galileo_hal_can talks
// to it exactly as to the board, which lets the Pi and the firmware run
// together before any board is made.
//
//   motors_host --channel vcan0 [--boot-id 0x1234] [--rate 1.0]
//
// A console line "host truth" is answered by the host, not the firmware: the
// simulated robot's true pose in its odometry frame (it boots at 0, 0, 0).
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <stdexcept>
#include <string>

#include "sim_robot.h"
#include "socketcan.h"

namespace {

// Behind by more than this, the loop gives up catching up and counts an overrun.
constexpr int64_t kMaxLagNs = 100'000'000;

volatile sig_atomic_t g_stop = 0;

void on_signal(int)
{
    g_stop = 1;
}

struct Options {
    std::string channel;
    uint16_t boot_id = 0;
    double rate = 1.0;
};

[[noreturn]] void usage(const char *why)
{
    std::fprintf(stderr, "motors_host: %s\nusage: motors_host --channel <if> [--boot-id <n>] [--rate <x>]\n", why);
    std::exit(2);
}

Options parse(int argc, char **argv)
{
    Options o;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (i + 1 >= argc) {
            usage(("missing value for " + arg).c_str());
        }
        const char *value = argv[++i];
        char *end = nullptr;
        if (arg == "--channel") {
            o.channel = value;
        } else if (arg == "--boot-id") {
            const unsigned long id = std::strtoul(value, &end, 0);
            if (*end != '\0' || id == 0 || id > 0xFFFF) {
                usage("--boot-id must be 1..0xFFFF");
            }
            o.boot_id = static_cast<uint16_t>(id);
        } else if (arg == "--rate") {
            o.rate = std::strtod(value, &end);
            if (*end != '\0' || !(o.rate > 0.0) || !std::isfinite(o.rate)) {
                usage("--rate must be a positive factor of real time");
            }
        } else {
            usage(("unknown option " + arg).c_str());
        }
    }
    if (o.channel.empty()) {
        usage("--channel is required");
    }
    if (o.boot_id == 0) {
        // The board draws it from its hardware RNG at every boot.
        std::random_device rng;
        o.boot_id = static_cast<uint16_t>(1u + rng() % 0xFFFFu);
    }
    return o;
}

int64_t now_ns()
{
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<int64_t>(t.tv_sec) * 1'000'000'000 + t.tv_nsec;
}

void sleep_until(int64_t deadline_ns)
{
    const timespec t{static_cast<time_t>(deadline_ns / 1'000'000'000), static_cast<long>(deadline_ns % 1'000'000'000)};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr) == EINTR && !g_stop) {
    }
}

class Console {
public:
    explicit Console(SimRobot &robot) : robot_(robot)
    {
        open_ = fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK) == 0;
    }

    // Characters typed since the last call go to the firmware's console, line
    // by line so the host's own commands can be told apart.
    void poll()
    {
        char buf[256];
        while (open_) {
            const ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
            if (n == 0) {
                open_ = false;  // no console: the board runs on
            }
            if (n <= 0) {
                return;
            }
            for (ssize_t i = 0; i < n; i++) {
                feed(buf[i]);
            }
        }
    }

    // What the firmware printed since the last call.
    void flush()
    {
        if (!robot_.uart.empty()) {
            std::fwrite(robot_.uart.data(), 1, robot_.uart.size(), stdout);
            std::fflush(stdout);
            robot_.uart.clear();
        }
    }

private:
    void feed(char c)
    {
        if (c != '\r' && c != '\n') {
            line_ += c;
            return;
        }
        if (line_ == "host truth") {
            robot_.uart += "truth x=" + std::to_string(robot_.x) + " y=" + std::to_string(robot_.y) +
                           " th=" + std::to_string(robot_.theta) + "\r\n";
        } else {
            robot_.command(line_);
        }
        line_.clear();
    }

    SimRobot &robot_;
    std::string line_;
    bool open_ = false;
};

}  // namespace

int main(int argc, char **argv)
{
    const Options opt = parse(argc, argv);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    try {
        SocketCan bus(opt.channel);
        SimRobot robot;
        robot.boot_id = opt.boot_id;
        uint32_t refused = 0;
        robot.sys_bus = [&bus, &refused](const can_frame_t &f) {
            if (bus.send(f.id, f.len, f.data) != 0) {
                refused++;
                return -1;
            }
            return 0;
        };
        Console console(robot);
        std::printf("motors_host: %s, boot 0x%04X, x%.2f real time\n", opt.channel.c_str(), opt.boot_id, opt.rate);
        robot.boot();
        console.flush();

        const int64_t period_ns = static_cast<int64_t>(std::llround(1e6 / opt.rate));
        int64_t next = now_ns();
        uint32_t overruns = 0;
        while (!g_stop) {
            can_frame_t f{};
            while (bus.receive(f.id, f.len, f.data)) {
                robot.pi_send(f);
            }
            console.poll();
            robot.run_ms(1);
            console.flush();
            next += period_ns;
            const int64_t now = now_ns();
            if (now - next > kMaxLagNs) {
                next = now;
                overruns++;
            } else {
                sleep_until(next);
            }
        }
        std::printf("motors_host: stopped at %u ms, %u overruns, %u frames refused by %s\n", robot.now_ms, overruns,
                    refused, opt.channel.c_str());
    } catch (const std::runtime_error &e) {
        std::fprintf(stderr, "motors_host: %s\n", e.what());
        return 1;
    }
    return 0;
}
