// Control port: "knob" reads, "knob value" writes, one command per TCP
// connection on port 8080 (echo -n "speed 90" | nc 127.0.0.1 8080).
// Text knobs (street, title, artist, source) take the rest of the line,
// spaces included; "-" sets an empty text.
#include "DriveCycle.h"
#include "State.h"
#include "Threads.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

namespace {

int buttonFromName(const std::string &n)
{
    static const char *names[] = { "up", "down", "left", "right", "ok", "back" };
    for (int i = 0; i < 6; i++) if (n == names[i]) return i + 1;
    return 0;
}

std::string handle(const std::string &cmdIn, const std::string &arg, const std::string &rest)
{
    std::string cmd = cmdIn;
    std::transform(cmd.begin(), cmd.end(), cmd.begin(), ::tolower);
    const bool set = !arg.empty();
    char out[160];
    out[0] = 0;
    std::lock_guard<std::mutex> lock(g_state.mutex);
    EmuState &s = g_state;
    auto clampd = [](double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); };
    auto clampi = [](long v, long lo, long hi) { return v < lo ? lo : (v > hi ? hi : v); };

    // legacy raw knobs
    if (cmd == "speed")        { if (set) s.speed = atoi(arg.c_str()); else sprintf(out, "%d\n", s.speed); }
    else if (cmd == "rpm")     { if (set) s.rpm = atoi(arg.c_str()); else sprintf(out, "%d\n", s.rpm); }
    else if (cmd == "temp")    { if (set) s.temp = atoi(arg.c_str()); else sprintf(out, "%d\n", s.temp); }
    else if (cmd == "flow")    { if (set) s.flow = atoi(arg.c_str()); else sprintf(out, "%d\n", s.flow); }
    else if (cmd == "intake")  { if (set) s.intake = atoi(arg.c_str()); else sprintf(out, "%d\n", s.intake); }
    else if (cmd == "load")    { if (set) s.load = atoi(arg.c_str()); else sprintf(out, "%d\n", s.load); }
    // v1.2 engine detail PIDs, physical units
    else if (cmd == "iat")     { if (set) s.iat = (int)clampi(atol(arg.c_str()), -40, 215); else sprintf(out, "%d\n", s.iat); }
    else if (cmd == "throttle"){ if (set) s.throttle = (int)clampi(atol(arg.c_str()), 0, 100); else sprintf(out, "%d\n", s.throttle); }
    else if (cmd == "baro")    { if (set) s.baro = (int)clampi(atol(arg.c_str()), 0, 255); else sprintf(out, "%d\n", s.baro); }
    else if (cmd == "oilt")    { if (set) s.oilTemp = (int)clampi(atol(arg.c_str()), -40, 215); else sprintf(out, "%d\n", s.oilTemp); }
    // physical-unit knobs
    else if (cmd == "fuel")    { if (set) s.fuel = (unsigned char)(clampi(atol(arg.c_str()), 0, 100) * 255 / 100); else sprintf(out, "%d\n", s.fuel * 100 / 255); }
    else if (cmd == "volt")    { if (set) s.volt = (unsigned short)(atof(arg.c_str()) * 1000.0 + 0.5); else sprintf(out, "%.3f\n", s.volt / 1000.0); }
    else if (cmd == "ambient") { if (set) s.ambient = (unsigned char)(clampi(atol(arg.c_str()), -40, 215) + 40); else sprintf(out, "%d\n", (int)s.ambient - 40); }
    else if (cmd == "odo")     { if (set) s.odo = (unsigned int)(atof(arg.c_str()) * 10.0 + 0.5); else sprintf(out, "%.1f\n", s.odo / 10.0); }
    else if (cmd == "tt")      { if (set) s.telltales = (uint32_t)strtoul(arg.c_str(), NULL, 0); else sprintf(out, "0x%08X\n", s.telltales); }
    // battery / drive ECU
    else if (cmd == "soc")     { if (set) s.soc = clampd(atof(arg.c_str()), 0, 100); else sprintf(out, "%.1f\n", s.soc); }
    else if (cmd == "soh")     { if (set) s.soh = clampd(atof(arg.c_str()), 0, 100); else sprintf(out, "%.1f\n", s.soh); }
    else if (cmd == "packv")   { if (set) s.packVoltage = clampd(atof(arg.c_str()), 0, 6000); else sprintf(out, "%.1f\n", s.packVoltage); }
    else if (cmd == "packi")   { if (set) s.packCurrent = clampd(atof(arg.c_str()), -3000, 3000); else sprintf(out, "%.1f\n", s.packCurrent); }
    else if (cmd == "chg")     { if (set) s.charging = (int)clampi(atol(arg.c_str()), 0, 3); else sprintf(out, "%d\n", s.charging); }
    else if (cmd == "range")   { if (set) s.rangeKm = (int)clampi(atol(arg.c_str()), 0, 65000); else sprintf(out, "%d\n", s.rangeKm); }
    else if (cmd == "cons")    { if (set) s.consumption = (int)clampi(atol(arg.c_str()), -30000, 30000); else sprintf(out, "%d\n", s.consumption); }
    else if (cmd == "gear")    {
        if (set) { const char g = toupper(arg[0]); s.gear = g=='P'?0:g=='R'?1:g=='N'?2:g=='D'?3:g=='L'?4:(int)clampi(atol(arg.c_str()),0,4); }
        else sprintf(out, "%c\n", "PRNDL"[s.gear]);
    }
    else if (cmd == "pwr")     { if (set) s.powerState = (int)clampi(atol(arg.c_str()), 0, 3); else sprintf(out, "%d\n", s.powerState); }
    else if (cmd == "mrpm")    { if (set) s.motorRpm = (int)clampi(atol(arg.c_str()), 0, 65000); else sprintf(out, "%d\n", s.motorRpm); }
    else if (cmd == "power")   { if (set) s.motorPowerKw = clampd(atof(arg.c_str()), -3000, 3000); else sprintf(out, "%.1f\n", s.motorPowerKw); }
    // driver-assist ECU
    else if (cmd == "eco")     { if (set) s.ecoScore = (int)clampi(atol(arg.c_str()), 0, 100); else sprintf(out, "%d\n", s.ecoScore); }
    else if (cmd == "limit")   { if (set) s.speedLimit = (int)clampi(atol(arg.c_str()), 0, 254); else sprintf(out, "%d\n", s.speedLimit); }
    else if (cmd == "risk")    { if (set) s.collisionRisk = (int)clampi(atol(arg.c_str()), 0, 3); else sprintf(out, "%d\n", s.collisionRisk); }
    else if (cmd == "lane")    { if (set) s.laneState = (int)clampi(strtol(arg.c_str(), NULL, 0), 0, 15); else sprintf(out, "%d\n", s.laneState); }
    else if (cmd == "gap")     { if (set) s.leadGapM = clampd(atof(arg.c_str()), 0, 6000); else sprintf(out, "%.1f\n", s.leadGapM); }
    // v1.2 records
    else if (cmd == "cruise")  { if (set) s.cruiseState = (int)clampi(atol(arg.c_str()), 0, 3); else sprintf(out, "%d\n", s.cruiseState); }
    else if (cmd == "setspd")  { if (set) s.cruiseSetKmh = clampd(atof(arg.c_str()), 0, 6000); else sprintf(out, "%.1f\n", s.cruiseSetKmh); }
    else if (cmd == "gapset")  { if (set) s.cruiseGap = (int)clampi(atol(arg.c_str()), 0, 4); else sprintf(out, "%d\n", s.cruiseGap); }
    else if (cmd == "mode")    { if (set) s.driveMode = (int)clampi(atol(arg.c_str()), 0, 7); else sprintf(out, "%d\n", s.driveMode); }
    else if (cmd == "tp")      { if (set) for (double &p : s.tirePressure) p = clampd(atof(arg.c_str()), 0, 12.7);
                                 else sprintf(out, "%.2f %.2f %.2f %.2f\n", s.tirePressure[0], s.tirePressure[1], s.tirePressure[2], s.tirePressure[3]); }
    else if (cmd.size() == 3 && cmd.compare(0, 2, "tp") == 0 && cmd[2] >= '0' && cmd[2] <= '3') {
        double &p = s.tirePressure[cmd[2] - '0'];
        if (set) p = clampd(atof(arg.c_str()), 0, 12.7); else sprintf(out, "%.2f\n", p);
    }
    else if (cmd == "ttire")   { if (set) for (int &t : s.tireTemp) t = (int)clampi(atol(arg.c_str()), -127, 127);
                                 else sprintf(out, "%d %d %d %d\n", s.tireTemp[0], s.tireTemp[1], s.tireTemp[2], s.tireTemp[3]); }
    else if (cmd.size() == 6 && cmd.compare(0, 5, "ttire") == 0 && cmd[5] >= '0' && cmd[5] <= '3') {
        int &t = s.tireTemp[cmd[5] - '0'];
        if (set) t = (int)clampi(atol(arg.c_str()), -127, 127); else sprintf(out, "%d\n", t);
    }
    else if (cmd == "tripkm")  { if (set) s.tripKm = clampd(atof(arg.c_str()), 0, 400000000.0); else sprintf(out, "%.1f\n", s.tripKm); }
    else if (cmd == "tripmin") { if (set) s.tripMin = (int)clampi(atol(arg.c_str()), 0, 65000); else sprintf(out, "%d\n", s.tripMin); }
    else if (cmd == "tripavg") { if (set) s.tripAvgKmh = (int)clampi(atol(arg.c_str()), 0, 254); else sprintf(out, "%d\n", s.tripAvgKmh); }
    else if (cmd == "tripfuel"){ if (set) s.tripFuelL100 = clampd(atof(arg.c_str()), 0, 25.4); else sprintf(out, "%.1f\n", s.tripFuelL100); }
    else if (cmd == "chgkw")   { if (set) s.chargeKw = clampd(atof(arg.c_str()), -3000, 3000); else sprintf(out, "%.1f\n", s.chargeKw); }
    else if (cmd == "chgtarget"){ if (set) s.chargeTargetPct = clampd(atof(arg.c_str()), 0, 100); else sprintf(out, "%.1f\n", s.chargeTargetPct); }
    else if (cmd == "chgmin")  { if (set) s.chargeMin = (int)clampi(atol(arg.c_str()), 0, 65000); else sprintf(out, "%d\n", s.chargeMin); }
    else if (cmd == "plug")    { if (set) s.plug = (int)clampi(atol(arg.c_str()), 0, 2); else sprintf(out, "%d\n", s.plug); }
    else if (cmd == "belts")   { if (set) s.belts = (unsigned)strtoul(arg.c_str(), NULL, 0) & 0x7F; else sprintf(out, "0x%02X\n", s.belts); }
    else if (cmd == "seats")   { if (set) s.seats = (unsigned)strtoul(arg.c_str(), NULL, 0) & 0x7F; else sprintf(out, "0x%02X\n", s.seats); }
    else if (cmd == "doors")   { if (set) s.doors = (unsigned)strtoul(arg.c_str(), NULL, 0) & 0x3F; else sprintf(out, "0x%02X\n", s.doors); }
    else if (cmd == "windows") { if (set) s.windows = (unsigned)strtoul(arg.c_str(), NULL, 0) & 0x1F; else sprintf(out, "0x%02X\n", s.windows); }
    // v1.3
    else if (cmd == "tt2")     { if (set) s.telltales2 = (uint32_t)strtoul(arg.c_str(), NULL, 0) & 0x3FFF; else sprintf(out, "0x%08X\n", s.telltales2); }
    else if (cmd == "btn")     {   // btn <up|down|left|right|ok|back> [long]
        const int b = buttonFromName(arg);
        if (!b) sprintf(out, "usage: btn up|down|left|right|ok|back [long]\n");
        else { s.pressButton(b, rest.find("long") != std::string::npos); sprintf(out, "%u\n", s.buttonCounter); }
    }
    else if (cmd == "held")    { if (set) s.buttonsHeld = (unsigned)strtoul(arg.c_str(), NULL, 0) & 0x3F; else sprintf(out, "0x%02X\n", s.buttonsHeld); }
    else if (cmd == "lka")     { if (set) s.laneKeep = (int)clampi(atol(arg.c_str()), 0, 4); else sprintf(out, "%d\n", s.laneKeep); }
    else if (cmd == "fuelrange"){ if (set) s.fuelRangeKm = (int)clampi(atol(arg.c_str()), 0, 65534); else sprintf(out, "%d\n", s.fuelRangeKm); }
    else if (cmd == "fueleco") { if (set) s.fuelEconomy = clampd(atof(arg.c_str()), -1, 6553); else sprintf(out, "%.1f\n", s.fuelEconomy); }
    else if (cmd == "fuelrate"){ if (set) s.fuelRateLph = clampd(atof(arg.c_str()), 0, 655); else sprintf(out, "%.2f\n", s.fuelRateLph); }
    else if (cmd == "route")   { if (set) s.routeState = (int)clampi(atol(arg.c_str()), 0, 4); else sprintf(out, "%d\n", s.routeState); }
    else if (cmd == "man")     { if (set) s.navManoeuvre = (int)clampi(atol(arg.c_str()), 0, 13); else sprintf(out, "%d\n", s.navManoeuvre); }
    else if (cmd == "navdist") { if (set) s.navDistM = (int)clampi(atol(arg.c_str()), 0, 65534); else sprintf(out, "%d\n", s.navDistM); }
    else if (cmd == "eta")     { if (set) s.navEtaMin = (int)clampi(atol(arg.c_str()), 0, 65534); else sprintf(out, "%d\n", s.navEtaMin); }
    else if (cmd == "road")    { if (set) s.navRoad = (int)clampi(atol(arg.c_str()), 0, 6); else sprintf(out, "%d\n", s.navRoad); }
    else if (cmd == "remaining"){ if (set) s.navRemainingKm = clampd(atof(arg.c_str()), 0, 6553); else sprintf(out, "%.1f\n", s.navRemainingKm); }
    else if (cmd == "lanes")   {   // lanes <count> <recommended mask> <arrow,arrow,...>   (lanes 0 = none)
        if (set) {
            std::stringstream ls(rest);
            int n = 0; std::string rec, arrows;
            ls >> n >> rec >> arrows;
            s.laneCount = (int)clampi(n, 0, 8);
            s.lanesRecommended = (unsigned)strtoul(rec.c_str(), NULL, 0) & ((1u << s.laneCount) - 1u);
            std::stringstream as(arrows);
            std::string a;
            for (int i = 0; i < 8; i++) s.laneArrows[i] = (i < s.laneCount && std::getline(as, a, ',')) ? (int)clampi(atol(a.c_str()), 0, 7) : 0;
        } else {
            int k = sprintf(out, "%d 0x%02X ", s.laneCount, s.lanesRecommended);
            for (int i = 0; i < s.laneCount; i++) k += sprintf(out + k, i ? ",%d" : "%d", s.laneArrows[i]);
            sprintf(out + k, "\n");
        }
    }
    else if (cmd == "street" || cmd == "title" || cmd == "artist" || cmd == "source") {
        std::string &t = cmd == "street" ? s.street : cmd == "title" ? s.mediaTitle : cmd == "artist" ? s.mediaArtist : s.mediaSource;
        if (set) t = rest == "-" ? std::string() : rest.substr(0, 90);
        else snprintf(out, sizeof out, "%s\n", t.c_str());
    }
    else if (cmd == "car")     { sprintf(out, "%s\n", EmuState::carName(s.car)); }
    else if (cmd == "reset")   { s.resetKnobs(); sprintf(out, "ok\n"); }
    else if (cmd == "cycle")   {   // pause/resume the drive cycle; knobs win while paused
        if (set) g_cycleRunning = (arg == "start" || arg == "1" || arg == "on");
        else sprintf(out, "%s\n", g_cycleRunning ? "running" : "stopped");
    }
    else                       { sprintf(out, "unknown command\n"); }
    return out;
}

} // namespace

void socket_listener()
{
    int sockfd;
    struct sockaddr_in server_addr;
    if ((sockfd = socket(AF_INET, SOCK_STREAM, 0)) < 0) { perror("Socket creation failed"); return; }
    int reuse = 1;   // so a restart is not refused by the previous run's TIME_WAIT sockets
    setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(g_controlPort);
    if (bind(sockfd, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) { perror("Socket bind failed"); close(sockfd); return; }
    if (listen(sockfd, 3) < 0) { perror("Socket listen failed"); close(sockfd); return; }
    std::cout << "Socket listener started on port " << g_controlPort << ".\n";

    while (g_running)
    {
        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(sockfd, &read_fds);
        struct timeval timeout = { 1, 0 };
        int activity = select(sockfd + 1, &read_fds, NULL, NULL, &timeout);
        if (activity < 0 && errno != EINTR) { perror("Select error"); break; }
        if (!FD_ISSET(sockfd, &read_fds))
            continue;
        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);
        int new_socket = accept(sockfd, (struct sockaddr*)&client_addr, &addr_len);
        if (new_socket < 0) { if (g_running) perror("Socket accept failed"); break; }
        char buffer[1024] = {0};
        ssize_t n = read(new_socket, buffer, sizeof(buffer) - 1);
        if (n > 0)
        {
            std::string cmd, arg, rest;
            std::stringstream msg(std::string(buffer, (size_t)n));
            msg >> cmd;
            std::getline(msg, rest, '\n');             // the rest of the line, for text knobs
            const size_t b = rest.find_first_not_of(" \t"), e = rest.find_last_not_of(" \t\r");
            rest = b == std::string::npos ? std::string() : rest.substr(b, e - b + 1);
            std::stringstream(rest) >> arg;
            const std::string reply = handle(cmd, arg, rest);
            if (!reply.empty())
                if (write(new_socket, reply.c_str(), reply.size()) < 0) perror("write");
        }
        close(new_socket);
    }
    close(sockfd);
    std::cout << "Socket listener stopped.\n";
}
