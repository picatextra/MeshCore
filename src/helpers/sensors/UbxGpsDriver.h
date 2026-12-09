#pragma once

#include "NmeaGpsDriver.h"

// Serial driver for u-blox M10 receivers in UBX binary mode, such as the HGLRC
// M100 Mini (UBX-M10050, ships at 115200 baud). The receiver is set up with
// UBX-CFG-VALSET (M10 firmware has no legacy CFG-PRT / CFG-MSG): UBX in and out on
// UART1, NMEA output off, UBX-NAV-PVT once per second. The settings go to RAM and
// battery-backed RAM only, never to flash, so the module keeps its own saved setup
// for other uses (e.g. a flight controller).
//
// Build flags:
//   GPS_UBX_BAUD_RATE        first baud rate tried (default 115200, the M100 Mini's rate)
//   GPS_UBX_BAUD_PROBE_LIST  rates tried next if the receiver does not answer
//   GPS_UBX_DYNMODEL         CFG-NAVSPG-DYNMODEL: 0 portable (default), 2 stationary,
//                            3 pedestrian, 4 automotive, 6..8 airborne
//   GPS_UBX_PSM_PERIOD       seconds between position updates in the receiver's own
//                            power save mode; 0 = always tracking at 1 Hz (default)
//   GPS_UBX_PSM_MODE         1 on/off operation (PSMOO, default): the receiver sleeps
//                            between fixes, for periods of a minute or more (>= 5 s);
//                            2 cyclic tracking (PSMCT): it stays locked on the
//                            satellites, for short periods (<= 65 s)
//   GPS_UBX_PSM_ONTIME       seconds to keep tracking after each PSMOO fix (default 5,
//                            enough for the clock sync, which needs a few fixes in a row)

#ifndef GPS_UBX_BAUD_RATE
    #define GPS_UBX_BAUD_RATE 115200
#endif

#ifndef GPS_UBX_BAUD_PROBE_LIST
    #define GPS_UBX_BAUD_PROBE_LIST 115200, 38400, 9600, 57600, 230400
#endif

#ifndef GPS_UBX_DYNMODEL
    #define GPS_UBX_DYNMODEL 0
#endif

#ifndef GPS_UBX_PSM_PERIOD
    #define GPS_UBX_PSM_PERIOD 0
#endif

#ifndef GPS_UBX_PSM_ONTIME
    #define GPS_UBX_PSM_ONTIME 5
#endif

#ifndef GPS_UBX_PSM_MODE
    #define GPS_UBX_PSM_MODE 1
#endif

static_assert(GPS_UBX_PSM_MODE == 1 || GPS_UBX_PSM_MODE == 2,
              "GPS_UBX_PSM_MODE must be 1 (PSMOO) or 2 (PSMCT)");
static_assert(GPS_UBX_PSM_PERIOD == 0 || GPS_UBX_PSM_MODE != 1 || GPS_UBX_PSM_PERIOD >= 5,
              "GPS_UBX_PSM_PERIOD must be 0 or at least 5 seconds with PSMOO");
static_assert(GPS_UBX_PSM_PERIOD == 0 || GPS_UBX_PSM_MODE != 2 || GPS_UBX_PSM_PERIOD <= 65,
              "GPS_UBX_PSM_PERIOD must be at most 65 seconds with PSMCT (CFG-RATE-MEAS is in ms, U2)");

#ifndef GPS_UBX_ACK_TIMEOUT_MS
    #define GPS_UBX_ACK_TIMEOUT_MS 250
#endif

// Incremental UBX frame parser. process() returns true when a frame with a valid
// checksum has been read; its fields stay valid until the next byte.
class UbxParser {
public:
    static constexpr uint16_t MAX_PAYLOAD = 100;   // NAV-PVT is 92 bytes
    static constexpr uint16_t MAX_FRAME = 1024;    // longer frames are treated as noise

    uint8_t cls = 0;
    uint8_t id = 0;
    uint16_t len = 0;
    uint8_t payload[MAX_PAYLOAD];
    uint32_t framesOk = 0;
    uint32_t framesBad = 0;

    void clear() { _state = 0; }

    bool process(uint8_t c) {
        switch (_state) {
        case 0:
            if (c == 0xB5) _state = 1;
            break;
        case 1:
            _state = (c == 0x62) ? 2 : (c == 0xB5 ? 1 : 0);
            break;
        case 2:
            cls = c; _ckA = 0; _ckB = 0; add(c); _state = 3;
            break;
        case 3:
            id = c; add(c); _state = 4;
            break;
        case 4:
            len = c; add(c); _state = 5;
            break;
        case 5:
            len |= (uint16_t)c << 8; add(c);
            if (len > MAX_FRAME) { _state = 0; framesBad++; break; }
            _idx = 0;
            _state = len > 0 ? 6 : 7;
            break;
        case 6:
            if (_idx < MAX_PAYLOAD) payload[_idx] = c;
            add(c);
            if (++_idx >= len) _state = 7;
            break;
        case 7:
            if (c == _ckA) { _state = 8; } else { _state = 0; framesBad++; }
            break;
        case 8:
            _state = 0;
            if (c != _ckB) { framesBad++; break; }
            if (len > MAX_PAYLOAD) break;   // valid but too long to keep (not needed)
            framesOk++;
            return true;
        }
        return false;
    }

    static uint16_t u2(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
    static uint32_t u4(const uint8_t* p) {
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }
    static int32_t i4(const uint8_t* p) { return (int32_t)u4(p); }

private:
    uint8_t _state = 0;
    uint8_t _ckA = 0;
    uint8_t _ckB = 0;
    uint16_t _idx = 0;

    void add(uint8_t c) { _ckA += c; _ckB += _ckA; }
};

class UbxGpsDriver : public NmeaGpsDriver {
public:
    static constexpr uint8_t CLS_NAV = 0x01;
    static constexpr uint8_t CLS_RXM = 0x02;
    static constexpr uint8_t CLS_ACK = 0x05;
    static constexpr uint8_t CLS_CFG = 0x06;
    static constexpr uint8_t ID_NAV_PVT = 0x07;
    static constexpr uint8_t ID_RXM_PMREQ = 0x41;
    static constexpr uint8_t ID_CFG_VALSET = 0x8A;

private:
    UbxParser _parser;   // only for ACKs while configuring
    bool _configured = false;
    bool _psmActive = false;

    struct CfgItem {
        uint32_t key;
        uint8_t size;    // value size in bytes: 1, 2 or 4
        uint32_t value;
    };

    static void put(uint8_t*& p, uint32_t v, uint8_t size) {
        for (uint8_t i = 0; i < size; i++) *p++ = (uint8_t)(v >> (8 * i));
    }

    // UART RX activity wakes the receiver from backup sleep (see sleep()) and from
    // the inactive phase of power save mode. The first bytes after wake-up can be
    // lost, so these are only filler.
    void wake() {
        static const uint8_t filler[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
        write(filler, sizeof(filler));
        delay(100);
    }

    // CFG-VALSET to RAM and BBR, waits for ACK-ACK
    bool valset(const CfgItem* items, uint8_t count, uint32_t timeout_ms) {
        uint8_t payload[4 + 16 * 8];
        if (count > 16) return false;
        uint8_t* p = payload;
        *p++ = 0x00;         // version
        *p++ = 0x01 | 0x02;  // layers: RAM | BBR (not flash)
        *p++ = 0x00;         // reserved
        *p++ = 0x00;
        for (uint8_t i = 0; i < count; i++) {
            put(p, items[i].key, 4);
            put(p, items[i].value, items[i].size);
        }
        sendUbx(CLS_CFG, ID_CFG_VALSET, payload, (uint16_t)(p - payload));
        return waitAck(CLS_CFG, ID_CFG_VALSET, timeout_ms);
    }

    // true on ACK-ACK for cls/id, false on ACK-NAK or timeout
    bool waitAck(uint8_t cls, uint8_t id, uint32_t timeout_ms) {
        _parser.clear();
        const uint32_t start = millis();
        while ((uint32_t)(millis() - start) < timeout_ms) {
            if (available() <= 0) { delay(1); continue; }
            if (!_parser.process((uint8_t)read())) continue;
            if (_parser.cls == CLS_ACK && _parser.len == 2 &&
                _parser.payload[0] == cls && _parser.payload[1] == id) {
                return _parser.id == 0x01;   // 0x01 ACK, 0x00 NAK
            }
        }
        return false;
    }

    bool tryBaud(uint32_t baud) {
        reopenSerial(baud);
        if (!configure(GPS_UBX_ACK_TIMEOUT_MS)) return false;
        setBaudRate(baud);
        MESH_DEBUG_PRINTLN("UBX GPS found at %lu baud", (unsigned long)baud);
        return true;
    }

public:
    UbxGpsDriver(UART_TYPE& serial, int txPin = PIN_GPS_TX, int rxPin = PIN_GPS_RX,
                 int resetPin = GPS_RESET, int enablePin = GPS_EN,
                 RefCountedDigitalPin* peripheralPower = nullptr,
                 int enableActive = GPS_EN_ACTIVE, int resetActive = GPS_RESET_ACTIVE,
                 uint32_t baudRate = GPS_UBX_BAUD_RATE)
        : NmeaGpsDriver(serial, txPin, rxPin, resetPin, enablePin, peripheralPower,
                        enableActive, resetActive, baudRate) {}

    void sendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
        uint8_t head[6] = { 0xB5, 0x62, cls, id, (uint8_t)len, (uint8_t)(len >> 8) };
        uint8_t ckA = 0, ckB = 0;
        for (uint8_t i = 2; i < 6; i++) { ckA += head[i]; ckB += ckA; }
        for (uint16_t i = 0; i < len; i++) { ckA += payload[i]; ckB += ckA; }
        const uint8_t ck[2] = { ckA, ckB };
        write(head, sizeof(head));
        if (len > 0) write(payload, len);
        write(ck, sizeof(ck));
    }

    // Puts the receiver in UBX-only mode with NAV-PVT at 1 Hz. Blocks up to about
    // 100 ms + 3 * timeout_ms. Returns true if the receiver acknowledged the main settings.
    bool configure(uint32_t timeout_ms = GPS_UBX_ACK_TIMEOUT_MS) {
        static const CfgItem required[] = {
            { 0x10730001, 1, 1 },     // CFG-UART1INPROT-UBX
            { 0x10740001, 1, 1 },     // CFG-UART1OUTPROT-UBX
            { 0x10740002, 1, 0 },     // CFG-UART1OUTPROT-NMEA
            { 0x30210001, 2, 1000 },  // CFG-RATE-MEAS: 1000 ms (FPV modules ship at 10 Hz)
            { 0x30210002, 2, 1 },     // CFG-RATE-NAV: one solution per measurement
            { 0x20910007, 1, 1 },     // CFG-MSGOUT-UBX_NAV_PVT_UART1
        };
        // Messages a flight controller may have left enabled, and the dynamic model.
        // Sent apart: one unknown key would make the receiver NAK the whole set.
        static const CfgItem optional[] = {
            { 0x20110021, 1, GPS_UBX_DYNMODEL },  // CFG-NAVSPG-DYNMODEL
            { 0x2091002a, 1, 0 },     // CFG-MSGOUT-UBX_NAV_POSLLH_UART1
            { 0x2091001b, 1, 0 },     // CFG-MSGOUT-UBX_NAV_STATUS_UART1
            { 0x20910039, 1, 0 },     // CFG-MSGOUT-UBX_NAV_DOP_UART1
            { 0x20910016, 1, 0 },     // CFG-MSGOUT-UBX_NAV_SAT_UART1
            { 0x20910043, 1, 0 },     // CFG-MSGOUT-UBX_NAV_VELNED_UART1
            { 0x2091005c, 1, 0 },     // CFG-MSGOUT-UBX_NAV_TIMEUTC_UART1
        };
        if (!hasSerial()) return false;
        wake();   // it may be asleep in power save mode
        _configured = valset(required, sizeof(required) / sizeof(required[0]), timeout_ms);
        if (_configured) valset(optional, sizeof(optional) / sizeof(optional[0]), timeout_ms);
        // full power until the location provider has a good fix (see setPowerSave())
        if (_configured) setPowerSave(false, timeout_ms);
        return _configured;
    }

    // Power save mode, GPS_UBX_PSM_MODE:
    //  - on/off (PSMOO): the receiver wakes every GPS_UBX_PSM_PERIOD seconds, gets a fix,
    //    tracks for GPS_UBX_PSM_ONTIME seconds and sleeps again.
    //  - cyclic tracking (PSMCT): the receiver keeps tracking with one measurement every
    //    GPS_UBX_PSM_PERIOD seconds (set with CFG-RATE-MEAS) and idles in between.
    // Power save only starts once the receiver has a fix: a cold start needs continuous
    // tracking to download the satellite data. enable = false (or GPS_UBX_PSM_PERIOD 0)
    // selects full power, which also clears a power save mode left in battery-backed RAM.
    bool setPowerSave(bool enable, uint32_t timeout_ms = GPS_UBX_ACK_TIMEOUT_MS) {
        static const CfgItem psmct[] = {
            { 0x30210001, 2, GPS_UBX_PSM_PERIOD * 1000UL },  // CFG-RATE-MEAS: the PSMCT period
            { 0x10d0000a, 1, 1 },                   // CFG-PM-UPDATEEPH: keep ephemeris fresh
            { 0x20d00001, 1, 2 },                   // CFG-PM-OPERATEMODE: PSMCT
        };
        static const CfgItem psm[] = {
            { 0x40d00002, 4, GPS_UBX_PSM_PERIOD },  // CFG-PM-POSUPDATEPERIOD
            { 0x40d00003, 4, GPS_UBX_PSM_PERIOD },  // CFG-PM-ACQPERIOD: retry after a failed fix
            { 0x30d00005, 2, GPS_UBX_PSM_ONTIME },  // CFG-PM-ONTIME
            { 0x10d00009, 1, 1 },                   // CFG-PM-WAITTIMEFIX: on time starts at a time fix
            { 0x10d0000a, 1, 1 },                   // CFG-PM-UPDATEEPH: keep ephemeris fresh
            { 0x20d00001, 1, 1 },                   // CFG-PM-OPERATEMODE: PSMOO
        };
        static const CfgItem full[] = {
            { 0x20d00001, 1, 0 },                   // CFG-PM-OPERATEMODE: FULL
        };
        if (!enable || GPS_UBX_PSM_PERIOD == 0) {
            valset(full, sizeof(full) / sizeof(full[0]), timeout_ms);
            _psmActive = false;
        } else if (GPS_UBX_PSM_MODE == 2) {
            _psmActive = valset(psmct, sizeof(psmct) / sizeof(psmct[0]), timeout_ms);
            MESH_DEBUG_PRINTLN("UBX GPS cyclic tracking %s", _psmActive ? "on" : "refused");
        } else {
            _psmActive = valset(psm, sizeof(psm) / sizeof(psm[0]), timeout_ms);
            MESH_DEBUG_PRINTLN("UBX GPS power save %s", _psmActive ? "on" : "refused");
        }
        return _psmActive;
    }

    static constexpr bool powerSaveConfigured() { return GPS_UBX_PSM_PERIOD > 0; }

    bool isConfigured() const { return _configured; }
    bool isPowerSaveActive() const { return _psmActive; }

    // UBX-RXM-PMREQ: backup sleep until UART RX activity; begin() wakes it again.
    // Also sent when the board cuts the GPS power: the module may sit on an
    // always-on rail that the enable pin does not switch.
    void sleep() {
        uint8_t payload[16] = { 0 };   // version 0, duration 0 = until woken
        payload[8] = 0x02 | 0x04;      // flags: backup | force
        payload[12] = 0x08;            // wakeupSources: uartrx
        sendUbx(CLS_RXM, ID_RXM_PMREQ, payload, sizeof(payload));
        delay(20);   // let the UART finish sending
    }

    void begin() override {
        const bool wasStarted = isStarted();
        NmeaGpsDriver::begin();
        if (!wasStarted && isStarted()) wake();
        // the location provider configures the receiver once it answers
    }

    void reset() override {
        NmeaGpsDriver::reset();
        _configured = false;   // a reset pulse clears the RAM settings
        _psmActive = false;
    }

    void stop() override {
        if (isStarted()) sleep();
        _configured = false;
        _psmActive = false;
        NmeaGpsDriver::stop();
    }

    // Finds the receiver: tries the configured baud rate, then GPS_UBX_BAUD_PROBE_LIST,
    // and keeps the first rate at which the receiver acknowledges the setup.
    bool detect(uint32_t timeout_ms) override {
        if (!hasSerial()) return false;
        if (timeout_ms == 0) return available() > 0;   // quick "still there?" poll
        if (!isStarted()) return false;
        if (_configured) return true;

        static const uint32_t bauds[] = { GPS_UBX_BAUD_PROBE_LIST };
        const uint32_t configured = baudRate();
        const uint32_t start = millis();
        // give a freshly powered receiver a moment to boot
        while (available() <= 0 && (uint32_t)(millis() - start) < 1000) delay(10);

        if (tryBaud(configured)) return true;
        for (uint8_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++) {
            if ((uint32_t)(millis() - start) >= timeout_ms) break;
            if (bauds[i] != configured && tryBaud(bauds[i])) return true;
        }
        reopenSerial(configured);
        MESH_DEBUG_PRINTLN("UBX GPS not found");
        return false;
    }
};
