#pragma once

#include "UbxGpsDriver.h"
#include "LocationProvider.h"
#include <string.h>
#include "GpsGuard.h"   // epochFromFields(); the guard itself only with GPS_GUARD

// Location provider for u-blox receivers in UBX mode (see UbxGpsDriver), fed by
// UBX-NAV-PVT. Same behaviour as MicroNMEALocationProvider: last fix, periodic
// acquisition (`gps period`), first-fix timeout, one-shot acquisition, clock sync.
// With GPS_UBX_PSM_PERIOD the receiver sleeps between fixes on its own: leave the GPS
// on and `gps period` at 0, the last fix is kept between updates. Power save starts
// only after a good fix (and the clock sync); until then the receiver tracks at 1 Hz.
// GPS_UBX_DEBUG prints each NAV-PVT and the `gps diag` line every 5 s on Serial.

#ifndef GPS_PERIODIC_ACQUISITION_TIMEOUT_MS
    #define GPS_PERIODIC_ACQUISITION_TIMEOUT_MS 300000UL
#endif
#ifndef GPS_FIRST_FIX_TIMEOUT_MS
    #define GPS_FIRST_FIX_TIMEOUT_MS 3600000UL
#endif
#ifndef GPS_MIN_SATS_FOR_FIX
    #define GPS_MIN_SATS_FOR_FIX 5
#endif
#ifndef GPS_FIX_SETTLE_MS
    #define GPS_FIX_SETTLE_MS 10000UL
#endif
#ifndef GPS_3D_FIX_PREFERRED_MS
    #define GPS_3D_FIX_PREFERRED_MS 300000UL
#endif

class UbxLocationProvider : public LocationProvider {
    // the last UBX-NAV-PVT, decoded
    struct Pvt {
        bool fixOk = false;       // gnssFixOK, 2D/3D fix, position not flagged invalid
        bool timeOk = false;      // date and time valid and fully resolved
        uint8_t fixType = 0;      // 0 none, 2 2D, 3 3D, 4 GNSS + dead reckoning, 5 time only
        long latitude = 0;        // micro-degrees
        long longitude = 0;
        long altitude = 0;        // mm above mean sea level
        long satellites = 0;
        uint8_t dop10 = 255;      // position DOP in tenths (NAV-PVT has no HDOP), 255 = unknown
        uint8_t psmState = 0;     // 0 n/a, 1 enabled, 2 acquisition, 3 tracking, 4 power optimized, 5 inactive
        uint32_t epoch = 0;
    };

    UbxParser _parser;
    Pvt _pvt;
    mesh::RTCClock* _clock;
    UbxGpsDriver* _driver;
    unsigned long _pvt_ms = 0;
    bool _pvt_seen = false;
    unsigned long next_check = 0;
    long time_valid = 0;
    unsigned long _last_time_sync = 0;
    unsigned long _next_config = 0;
    uint32_t _config_retry_ms = 2000;
    unsigned long _psm_fix_ms = 0;     // first 3D fix since the receiver was configured, 0 = none
    unsigned long _next_psm = 0;
    uint32_t _gpsPeriodSeconds = 0;
    uint32_t _firstFixTimeoutSeconds = GPS_FIRST_FIX_TIMEOUT_MS / 1000UL;
    unsigned long _nextAcquisition = 0;
    unsigned long _acquisitionStarted = 0;
    unsigned long _firstFixInWindow = 0;
    bool _goodFixInWindow = false;
    bool _acquiringPeriodically = false;
    unsigned long _onceDeadline = 0;
    static const unsigned long TIME_SYNC_INTERVAL = 1800000;

    uint32_t _uart_bytes = 0;
    uint32_t _begin_calls = 0;
    uint32_t _stop_calls = 0;
    unsigned long _last_uart_ms = 0;
    bool _uart_seen = false;
#ifdef GPS_UBX_DEBUG
    unsigned long _next_debug = 0;
#endif
#ifdef GPS_GUARD
    GpsGuard _guard;
#endif

    static void formatAge(char* out, size_t out_size, bool seen, unsigned long timestamp) {
        if (!seen) snprintf(out, out_size, "never");
        else snprintf(out, out_size, "%lu", (unsigned long)(millis() - timestamp));
    }

    bool pvtCurrent() const { return _pvt_seen && (uint32_t)(millis() - _pvt_ms) <= 2000; }

    uint8_t currentFixMode() const {
        if (!pvtCurrent()) return 0;
        if (_pvt.fixType == 2) return 2;
        if (_pvt.fixType == 3 || _pvt.fixType == 4) return 3;
        return 1;
    }

    void clearPvt() {
        _pvt = Pvt();
        _pvt_seen = false;
        _parser.clear();
        time_valid = 0;
    }

    void scheduleConfigure(uint32_t delay_ms) {
        _next_config = millis() + delay_ms;
        _config_retry_ms = 2000;
    }

    void decodePvt(const uint8_t* p) {
        Pvt pvt;
        const uint8_t valid = p[11];
        const uint8_t flags = p[21];
        const uint8_t flags3 = p[78];
        pvt.fixType = p[20];
        pvt.fixOk = (flags & 0x01) && pvt.fixType >= 2 && pvt.fixType <= 4 && !(flags3 & 0x01);
        pvt.timeOk = (valid & 0x07) == 0x07;   // validDate, validTime, fullyResolved
        pvt.satellites = p[23];
        pvt.psmState = (flags >> 2) & 0x07;
        pvt.longitude = UbxParser::i4(p + 24) / 10;   // 1e-7 deg -> 1e-6 deg
        pvt.latitude = UbxParser::i4(p + 28) / 10;
        pvt.altitude = UbxParser::i4(p + 36);         // hMSL, mm
        const uint16_t pdop = UbxParser::u2(p + 76);  // 0.01
        pvt.dop10 = pdop / 10 >= 255 ? 254 : (uint8_t)(pdop / 10);
        if (pvt.timeOk) {
            pvt.epoch = GpsGuard::epochFromFields(UbxParser::u2(p + 4), p[6], p[7], p[8], p[9], p[10]);
            if (pvt.epoch == 0) pvt.timeOk = false;
        }
        _pvt = pvt;
        _pvt_ms = millis();
        _pvt_seen = true;
    }

    void startPeriodicAcquisition() {
        clearPvt();
        _driver->begin();
        _driver->reset();
        scheduleConfigure(500);
        _acquiringPeriodically = true;
        _acquisitionStarted = millis();
        _firstFixInWindow = 0;
        _goodFixInWindow = false;
    }

    void finishPeriodicAcquisition() {
        if (_firstFixInWindow == 0) fixStatsMiss();
        _driver->stop();
        clearPvt();
        _acquiringPeriodically = false;
        _nextAcquisition = millis() + _gpsPeriodSeconds * 1000UL;
    }

    // Returns true if the fix was accepted (stored, or kept out by a recent 3D fix).
    bool saveFix() {
        if (_pvt.satellites == 0) return false;
#ifdef GPS_GUARD
        if (!_guard.acceptFix(_pvt.latitude, _pvt.longitude, _pvt.satellites,
                              _pvt.dop10, getTimestamp())) return false;
#endif
        const uint8_t mode = currentFixMode();
        if (mode == 2 && _lastFix.valid && _lastFix.fixMode == 3 &&
            (uint32_t)(millis() - _lastFix.acquiredAt) < GPS_3D_FIX_PREFERRED_MS) return true;

        LastFix fix;
        fix.latitude = _pvt.latitude;
        fix.longitude = _pvt.longitude;
        fix.altitude = _pvt.altitude;
        fix.satellites = _pvt.satellites;
        fix.timestamp = getTimestamp();
        fix.acquiredAt = millis();
        fix.fixMode = mode;
        fix.valid = true;
        _lastFix = fix;
        return true;
    }

    void onPvt() {
#ifdef GPS_GUARD
        if (!_pvt.fixOk) _guard.noFix(_pvt.satellites);
#endif
        if (!_pvt.fixOk || !saveFix()) return;
        if (_firstFixInWindow == 0) {
            _firstFixInWindow = millis();
            fixStatsFix((uint32_t)(_firstFixInWindow - _acquisitionStarted));
        }
        // after a 2D fix the GPS stays on (up to the acquisition timeout) for a 3D fix
        if (currentFixMode() == 3) _goodFixInWindow = true;
        if (currentFixMode() == 3 && _psm_fix_ms == 0 && _driver->isConfigured()) {
            _psm_fix_ms = millis();
            if (_psm_fix_ms == 0) _psm_fix_ms = 1;
        }
        if (_acquiringPeriodically && _goodFixInWindow && timeSyncSettled() &&
            (_pvt.satellites >= GPS_MIN_SATS_FOR_FIX ||
             (uint32_t)(millis() - _firstFixInWindow) >= GPS_FIX_SETTLE_MS)) {
            finishPeriodicAcquisition();
        }
    }

    void updateTime() {
        if (!isValid()) time_valid = 0;   // no stale time

        if ((long)(millis() - next_check) <= 0) return;
        next_check = millis() + 1000;

        if (!_time_sync_needed && _clock != nullptr &&
            (millis() - _last_time_sync) > TIME_SYNC_INTERVAL) {
            _time_sync_needed = true;
        }
        if (_time_sync_needed && time_valid > 2 && _clock != nullptr && timeSyncAllowed()) {
            _clock->setCurrentTime(getTimestamp());
            _time_sync_needed = false;
            _last_time_sync = millis();
        }
        if (isValid()) time_valid++;
    }

    bool timeSyncSettled() const {
        return _clock == nullptr || !_time_sync_needed || time_valid > 3;
    }

    bool timeSyncAllowed() {
#ifdef GPS_GUARD
        return _guard.acceptTime(getTimestamp(), _clock->getCurrentTime());
#else
        return true;
#endif
    }

public:
    UbxLocationProvider(UbxGpsDriver& driver, mesh::RTCClock* clock = nullptr)
        : _clock(clock), _driver(&driver) {}

    void begin() override {
        _begin_calls++;
        _onceDeadline = 0;
        const bool wasActive = _driver->isActive();
        _driver->begin();
        if (!wasActive) {
            _acquisitionStarted = millis();
            _firstFixInWindow = 0;
            _goodFixInWindow = false;
            scheduleConfigure(500);
        }
        if (_gpsPeriodSeconds > 0 && _driver->isActive()) {
            clearPvt();
            _acquiringPeriodically = true;
            _acquisitionStarted = millis();
            _firstFixInWindow = 0;
            _goodFixInWindow = false;
        }
    }

    void reset() override {
        _driver->reset();
        scheduleConfigure(500);
    }

    void stop() override {
        _stop_calls++;
        _onceDeadline = 0;
        _acquiringPeriodically = false;
        _driver->stop();
        clearPvt();
    }

    bool isActive() override { return _driver->isActive(); }
    bool hasHardwareEnableState() const override { return _driver->hasHardwareEnableState(); }
    bool isHardwareEnabled() const override { return _driver->isHardwareEnabled(); }
    bool detect(uint32_t timeout_ms) override { return _driver->detect(timeout_ms); }

    void setGpsPeriod(uint32_t seconds) override {
        _gpsPeriodSeconds = seconds;
        _nextAcquisition = millis();
        _acquiringPeriodically = false;
    }
    uint32_t getGpsPeriod() const override { return _gpsPeriodSeconds; }
    void setFirstFixTimeout(uint32_t seconds) override { _firstFixTimeoutSeconds = seconds; }
    uint32_t getFirstFixTimeout() const override { return _firstFixTimeoutSeconds; }
    uint32_t getAcquisitionAge() const override {
        return (uint32_t)(millis() - _acquisitionStarted) / 1000UL;
    }

    bool startOnce() override {
        if (_gpsOn) {
            _nextAcquisition = millis();
            return true;
        }
        setGpsOn(true);
        _onceDeadline = millis() + GPS_PERIODIC_ACQUISITION_TIMEOUT_MS;
        return true;
    }

    void syncTime() override {
        time_valid = 0;
        LocationProvider::syncTime();
    }

#ifdef GPS_GUARD
    GpsGuard* getGuard() override { return &_guard; }
    bool hasValidFix() override { return _lastFix.valid; }
    long getLatitude() override { return _lastFix.latitude; }
    long getLongitude() override { return _lastFix.longitude; }
    long getAltitude() override { return _lastFix.altitude; }
#else
    long getLatitude() override { return _lastFix.valid ? _lastFix.latitude : _pvt.latitude; }
    long getLongitude() override { return _lastFix.valid ? _lastFix.longitude : _pvt.longitude; }
    long getAltitude() override { return _lastFix.valid ? _lastFix.altitude : _pvt.altitude; }
#endif
    long satellitesCount() override {
        return _lastFix.valid ? _lastFix.satellites : (pvtCurrent() ? _pvt.satellites : 0);
    }
    bool isValid() override { return pvtCurrent() && _pvt.fixOk; }

    long getTimestamp() override {
        return (pvtCurrent() && _pvt.timeOk) ? (long)_pvt.epoch : _lastFix.timestamp;
    }

    bool getClockOffset(long& offset) override {
        if (_clock == nullptr || !isValid() || !_pvt.timeOk || time_valid < 3) return false;
        offset = (long)getTimestamp() - (long)_clock->getCurrentTime();
        return true;
    }

    bool applyTimeNow() override {
        if (_clock == nullptr || !isValid() || !_pvt.timeOk || time_valid < 3) return false;
        _clock->setCurrentTime(getTimestamp());
        _time_sync_needed = false;
        _last_time_sync = millis();
        return true;
    }

    void drain() override { _driver->drain(); }
    // NMEA input stays enabled on the receiver, so vendor commands still work
    void sendSentence(const char* sentence) override { _driver->sendNmeaSentence(sentence); }

    void loop() override {
        if (_driver->pollGpsSwitch()) _gpsOn = true;

        if (_onceDeadline != 0) {
            if (_goodFixInWindow && (long)(_onceDeadline - (millis() + GPS_FIX_SETTLE_MS)) > 0) {
                _onceDeadline = millis() + GPS_FIX_SETTLE_MS;
            }
            if ((long)(millis() - _onceDeadline) >= 0) {
                if (_driver->isActive()) {
                    setGpsOn(false);
                } else {
                    _gpsOn = false;
                    _onceDeadline = 0;
                    _acquiringPeriodically = false;
                }
            }
        }

        if (_gpsOn && _gpsPeriodSeconds > 0 && !_acquiringPeriodically &&
            (long)(millis() - _nextAcquisition) >= 0) {
            startPeriodicAcquisition();
        }

        // (re)apply the UBX setup after power-up or reset, retrying until acknowledged
        if (!_driver->isConfigured()) _psm_fix_ms = 0;   // configure() selects full power
        if (_driver->isActive() && !_driver->isConfigured() && (long)(millis() - _next_config) >= 0) {
            // configure() blocks while it waits for the ACK: back off up to 30 s
            if (!_driver->configure()) {
                _next_config = millis() + _config_retry_ms;
                if (_config_retry_ms < 30000) _config_retry_ms *= 2;
            }
        }

        while (_driver->available() > 0) {
            const uint8_t c = (uint8_t)_driver->read();
            _uart_bytes++;
            _last_uart_ms = millis();
            _uart_seen = true;
            if (!_parser.process(c)) continue;
            if (_parser.cls == UbxGpsDriver::CLS_NAV && _parser.id == UbxGpsDriver::ID_NAV_PVT &&
                _parser.len == 92) {
                decodePvt(_parser.payload);
#ifdef GPS_UBX_DEBUG
                Serial.printf("UBX PVT type:%u ok:%u sv:%ld pdop:%u.%u psm:%u lat:%ld lon:%ld alt:%ldmm t:%lu\n",
                    _pvt.fixType, _pvt.fixOk ? 1U : 0U, _pvt.satellites, _pvt.dop10 / 10, _pvt.dop10 % 10,
                    _pvt.psmState, _pvt.latitude, _pvt.longitude, _pvt.altitude, (unsigned long)_pvt.epoch);
#endif
                onPvt();
            }
        }

        // power save once the receiver has a good fix and the clock sync has had its chance
        if (UbxGpsDriver::powerSaveConfigured() && _psm_fix_ms != 0 && _driver->isActive() &&
            _driver->isConfigured() && !_driver->isPowerSaveActive() && timeSyncSettled() &&
            (long)(millis() - _next_psm) >= 0 &&
            ((pvtCurrent() && _pvt.satellites >= GPS_MIN_SATS_FOR_FIX) ||
             (uint32_t)(millis() - _psm_fix_ms) >= GPS_FIX_SETTLE_MS)) {
            if (!_driver->setPowerSave(true)) _next_psm = millis() + 30000;   // retry later
        }

        if (_acquiringPeriodically) {
            const uint32_t limit = _lastFix.valid ? GPS_PERIODIC_ACQUISITION_TIMEOUT_MS
                                                  : _firstFixTimeoutSeconds * 1000UL;
            if (limit > 0 && (uint32_t)(millis() - _acquisitionStarted) >= limit) {
                finishPeriodicAcquisition();
            }
        }

        updateTime();

#ifdef GPS_UBX_DEBUG
        if ((long)(millis() - _next_debug) >= 0) {
            _next_debug = millis() + 5000;
            char diag[160];
            formatDiagnostics(diag, sizeof(diag));
            Serial.printf("GPS on:%u %s\n", _gpsOn ? 1U : 0U, diag);
        }
#endif
    }

    void formatDiagnostics(char* out, size_t out_size) override {
        if (out_size == 0) return;
        char uart_age[11];
        char pvt_age[11];
        char fix_age[11];
        formatAge(uart_age, sizeof(uart_age), _uart_seen, _last_uart_ms);
        formatAge(pvt_age, sizeof(pvt_age), _pvt_seen, _pvt_ms);
        formatAge(fix_age, sizeof(fix_age), _lastFix.valid, _lastFix.acquiredAt);
        snprintf(out, out_size,
            "ubx en:%u cfg:%u psm:%u ub:%lu ua:%s ok:%lu bad:%lu pa:%s sat:%ld fix:%u fa:%s bc:%lu sc:%lu fm:%u",
            isActive() ? 1U : 0U,
            _driver->isConfigured() ? 1U : 0U,
            _driver->isPowerSaveActive() ? 1U : 0U,
            (unsigned long)_uart_bytes,
            uart_age,
            (unsigned long)_parser.framesOk,
            (unsigned long)_parser.framesBad,
            pvt_age,
            satellitesCount(),
            isValid() ? 1U : 0U,
            fix_age,
            (unsigned long)_begin_calls,
            (unsigned long)_stop_calls,
            currentFixMode());
    }
};
