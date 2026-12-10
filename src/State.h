// Shared emulator state: what the emulated car currently reports. Written by
// the control port, read by the ECU threads. One mutex, short critical
// sections; no thread holds it across a socket call.
#pragma once
#include <cstdint>
#include <mutex>
#include <set>
#include <string>

enum class CarType { Ice, Ev, Hybrid };

struct EmuState {
    std::mutex mutex;
    CarType car = CarType::Ice;

    // Legacy OBD-II knobs keep their raw-byte semantics (see README).
    unsigned short speed = 0x0058;    // PID 0x0D, km/h
    unsigned short temp = 35;         // PID 0x05 raw A (A - 40 degC)
    unsigned short rpm = 12;          // PID 0x0C raw A (rpm = A * 64)
    unsigned short flow = 0x0540;     // PID 0x10 raw
    unsigned char intake = 100;       // PID 0x0B raw A: manifold pressure, kPa (100 = no boost)
    unsigned char load = 0;           // PID 0x04 raw A
    // v1.2 engine detail over J1979 (ice, hybrid), physical units.
    int iat = 30;                     // PID 0x0F intake air temperature, degC
    int throttle = 0;                 // PID 0x11, percent
    int baro = 101;                   // PID 0x33, kPa
    int oilTemp = 95;                 // PID 0x5C, degC

    // Newer knobs take physical units.
    unsigned char fuel = 191;         // PID 0x2F raw A, 191 = 75 %
    unsigned short volt = 12600;      // PID 0x42 mV
    unsigned char ambient = 63;       // PID 0x46 raw A, 63 = 23 degC
    unsigned int odo = 105687;        // PID 0xA6 0.1 km
    uint32_t telltales = 0;           // 0x420 broadcast

    // Battery / drive ECU (ev, hybrid), physical units.
    double packVoltage = 388.0;       // V
    double packCurrent = 55.0;        // A, negative = charging
    double soc = 80.0;                // %
    double soh = 97.0;                // %
    int charging = 0;                 // 0 none, 1 AC, 2 DC, 3 complete
    int rangeKm = 290;
    int consumption = 165;            // Wh/km
    int gear = 3;                     // 0 P 1 R 2 N 3 D 4 L
    int powerState = 3;               // 0 off 1 acc 2 on 3 ready
    int motorRpm = 6600;
    double motorPowerKw = 21.3;       // negative = regeneration

    // Driver-assist ECU record (ev, hybrid): what an ADAS unit would report.
    int ecoScore = 78;                // 0..100
    int speedLimit = 50;              // km/h, 0 = none known
    int collisionRisk = 0;            // 0 none, 1 low, 2 medium, 3 high
    int laneState = 3;                // b0 left seen, b1 right seen, b2/b3 departures
    double leadGapM = 42.0;

    // v1.2 records on the battery / body ECU (ev, hybrid), physical units.
    int cruiseState = 0;              // DID 0x0105: 0 off, 1 standby, 2 active, 3 adaptive
    double cruiseSetKmh = 0.0;        //   set speed, 0 = none
    int cruiseGap = 0;                //   1..4, 0 = n/a
    int driveMode = 0;                //   0 normal, 1 eco, 2 comfort, 3 sport, 4 sport+, 5 all-terrain, 6 snow, 7 custom
    double tirePressure[4] = { 2.3, 2.3, 2.2, 2.2 };   // DID 0x0106, bar, FL FR RL RR
    int tireTemp[4] = { 35, 35, 33, 33 };              //   degC
    double tripKm = 12.3;             // DID 0x0107
    int tripMin = 18;
    int tripAvgKmh = 41;
    double tripFuelL100 = 6.5;        //   combustion fuel economy
    double chargeKw = 0.0;            // DID 0x0108
    double chargeTargetPct = 80.0;
    int chargeMin = 0;
    int plug = 0;                     //   0 none, 1 connected, 2 locked
    unsigned belts = 0x03;            // DID 0x0109: driver and front passenger fastened
    unsigned seats = 0x03;
    unsigned doors = 0x00;
    unsigned windows = 0x00;

    // v1.3 (car-can-proxy contract 1.3), physical units.
    uint32_t telltales2 = 0;          // 0x421 broadcast, the contract's second lamp word
    unsigned buttonsHeld = 0;         // 0x5C1 broadcast: steering-wheel buttons held (bit b-1)
    unsigned buttonCounter = 0;       //   events since start, mod 256 on the wire
    uint8_t buttonEvents[3] = {};     //   newest first, button | press << 4
    int laneKeep = 0;                 // DID 0x0105 byte 5: 0 none, 1 off, 2 standby, 3 active, 4 warning
    int fuelRangeKm = 520;            // DID 0x010A (hybrid only)
    double fuelEconomy = -1.0;        //   L/100 km, negative = standing
    double fuelRateLph = 0.6;
    int routeState = 0;               // DID 0x010B: 0 none, 1 idle, 2 guiding, 3 rerouting, 4 arrived
    int navManoeuvre = 0;             //   contract manoeuvre code
    int navDistM = 0;
    int navEtaMin = 0;
    int navRoad = 0;                  //   contract road class
    double navRemainingKm = 0.0;
    int laneCount = 0;                //   0..8
    unsigned lanesRecommended = 0;    //   bit 0 = leftmost
    int laneArrows[8] = {};           //   contract lane arrows, leftmost first
    std::string street;               // DID 0x010C, UTF-8
    std::string mediaTitle;           // DID 0x010D
    std::string mediaArtist;          // DID 0x010E
    std::string mediaSource;          // DID 0x010F
    // Record a button press (control port only: the drive cycle never presses).
    void pressButton(int button, bool longPress);

    // PIDs the OBD ECU serves for the current car type; bitmaps derive from it.
    std::set<uint8_t> servedPids;
    void selectCar(CarType c);
    // Every knob back to the values a fresh start has (car type kept).
    void resetKnobs();
    uint32_t supportedBitmap(uint8_t base) const;   // caller holds mutex or is single-threaded at startup
    bool hasBms() const { return car != CarType::Ice; }
    static const char *carName(CarType c);
    static bool parseCar(const std::string &s, CarType *out);
};

extern EmuState g_state;
