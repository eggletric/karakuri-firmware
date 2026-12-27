#pragma once

#include <Adafruit_TinyUSB.h>
#include <bearssl/bearssl_block.h>
#include "device/usbd_pvt.h"   // usbd_edpt_xfer: command replies bypass the vendor FIFO
#include "procon_usb.h"   // ProconUsb::TraceEntry (shared by the PTRACE writer)

// ==============================
// Switch 2 Pro Controller emulation (the fifth USB identity for dongle mode)
//
// Presents the dongle to a Switch 2 as a wired Pro Controller 2 (057E:2069), so the
// console sends its native HD rumble (output report 0x02) instead of the Switch 1
// format the 057E:2009 identity gets. The two 16-byte rumble blocks are handed to
// the BLE side untouched: the real Pro Controller 2 takes the same blocks over BLE.
//
// Protocol (ndeadly/switch2_controller_research; the command dispatcher and the
// canned flash / identity tables follow GP2040-CE's Switch2ProDriver, MIT License,
// itself based on mizuyoukanao/NX2-ProController-Emulation):
//   - IF HID: input report 0x09 on interrupt IN, rumble report 0x02 on interrupt OUT
//   - IF vendor (bulk OUT/IN): the command channel. Request
//     [cmd][0x91][0x00][sub][0][len][0][0] + data, reply
//     [cmd][0x01][0x00][sub][0][0xF8][0][0] + data
//   - EP0 vendor requests 0x02 (device info) / 0x03 (factory data) / 0x04: read by
//     the console right after SET_CONFIGURATION, before it touches the bulk channel
//   - pairing (cmd 0x15) runs over USB too; its one cryptographic step is
//     AES-128-ECB with a key derived from a public constant
// GL/GR/C are never reported as native buttons: the firmware owns them (assignment,
// macro control), so the caller hands over a state with those already resolved.
// The controller firmware version reported to the console is configurable (p2fw /
// p2dsp): a console that sees an older tuple offers a controller update, which this
// device cannot take. Firmware-update commands (0x0D) are ignored.
// Motion (IMU) is not sent yet: report 0x09 carries a packed format, not raw
// samples.
// ==============================

// Input state for report 0x09 (buttons already in the Pro Controller 2 USB layout)
struct Procon2UsbState {
    uint8_t buttons[3];        // [0] B/A/Y/X/R/ZR/+/RS  [1] dpad/L/ZL/-/LS  [2] HOME/CAPTURE
    uint16_t lx, ly, rx, ry;   // 0-4095, center 2048, up and right are larger
};

class Procon2Usb {
public:
    typedef ProconUsb::TraceEntry TraceEntry;

    static constexpr uint16_t USB_VID = 0x057E;
    static constexpr uint16_t USB_PID = 0x2069;

    // Default controller firmware tuple (what a current retail unit reported in
    // mid-2026): firmware 2.1.4, DSP 0.2.3. Packed as major | minor<<8 | patch<<16
    static constexpr uint32_t DEFAULT_FW = 0x00040102;
    static constexpr uint32_t DEFAULT_DSP = 0x00030200;

    // Button masks in report 0x09
    enum : uint8_t {
        B0_B = 0x01, B0_A = 0x02, B0_Y = 0x04, B0_X = 0x08,
        B0_R = 0x10, B0_ZR = 0x20, B0_PLUS = 0x40, B0_RSTICK = 0x80,
        B1_DOWN = 0x01, B1_RIGHT = 0x02, B1_LEFT = 0x04, B1_UP = 0x08,
        B1_L = 0x10, B1_ZL = 0x20, B1_MINUS = 0x40, B1_LSTICK = 0x80,
        B2_HOME = 0x01, B2_CAPTURE = 0x02,
        // B2 0x04 GR / 0x08 GL / 0x10 C exist on the real controller and are
        // deliberately never set here
    };

    // The Pro Controller 2's report descriptor: input 0x05 (common format, unused),
    // input 0x09 (2 bytes + 21 buttons + 4 x 12-bit axes + 52 bytes), output 0x02
    static constexpr uint8_t REPORT_DESCRIPTOR[] = {
        0x05, 0x01, 0x09, 0x05, 0xA1, 0x01, 0x85, 0x05, 0x05, 0xFF, 0x09, 0x01,
        0x15, 0x00, 0x26, 0xFF, 0x00, 0x95, 0x3F, 0x75, 0x08, 0x81, 0x02, 0x85,
        0x09, 0x09, 0x01, 0x95, 0x02, 0x81, 0x02, 0x05, 0x09, 0x19, 0x01, 0x29,
        0x15, 0x25, 0x01, 0x95, 0x15, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75,
        0x03, 0x81, 0x03, 0x05, 0x01, 0x09, 0x01, 0xA1, 0x00, 0x09, 0x30, 0x09,
        0x31, 0x09, 0x33, 0x09, 0x35, 0x26, 0xFF, 0x0F, 0x95, 0x04, 0x75, 0x0C,
        0x81, 0x02, 0xC0, 0x05, 0xFF, 0x09, 0x02, 0x26, 0xFF, 0x00, 0x95, 0x34,
        0x75, 0x08, 0x81, 0x02, 0x85, 0x02, 0x09, 0x01, 0x95, 0x3F, 0x91, 0x02,
        0xC0
    };

    // 1ms polling: the genuine descriptor says 4, but the one console-verified
    // implementation that bridges a BLE controller (PicoSwitch2) needs 1 for motion,
    // and the console accepts either
    Procon2Usb() : _hid(REPORT_DESCRIPTOR, sizeof(REPORT_DESCRIPTOR),
                        HID_ITF_PROTOCOL_NONE, 1 /*ms*/, true /*with OUT EP*/) {}

    // fw / dsp: packed version tuples (see DEFAULT_FW); 0 picks the default
    // withCdc: keep the core's CDC serial interface in front (HID becomes interface
    // 2, vendor 3). The console does not take that layout as a Pro Controller 2 —
    // it configures the device and then never talks to it — so the console-facing
    // boot drops CDC and reproduces the real interface / endpoint numbering; the
    // CDC layout only exists to reach the serial config channel from a PC
    bool begin(uint32_t fw, uint32_t dsp, bool withCdc) {
        _instance = this;
        _fw = fw ? fw : DEFAULT_FW;
        _dsp = dsp ? dsp : DEFAULT_DSP;
        _withCdc = withCdc;

        if (!withCdc) {
            // Drops the CDC interface the core added and restarts interface and
            // endpoint numbering: HID = interface 0 (0x81 / 0x01), vendor =
            // interface 1 (0x02 / 0x82)
            USBDevice.clearConfiguration();
            // clearConfiguration() also zeroes the device class and the library
            // has no setter for it; the descriptor callback hands out the live
            // struct, so patch EF/02/01 (IAD) back in through it
            tusb_desc_device_t *dev =
                (tusb_desc_device_t *)(uintptr_t)tud_descriptor_device_cb();
            dev->bDeviceClass = TUSB_CLASS_MISC;
            dev->bDeviceSubClass = MISC_SUBCLASS_COMMON;
            dev->bDeviceProtocol = MISC_PROTOCOL_IAD;
            USBDevice.setConfigurationAttribute(0xC0);   // self powered, as the real one
            USBDevice.setConfigurationMaxPower(500);
        }

        USBDevice.setID(USB_VID, USB_PID);
        USBDevice.setDeviceVersion(0x0200);   // bcdDevice of the real controller
        // Same policy as the other console identities: the console goes by VID/PID
        // and the vendor requests, so the manufacturer string stays neutral
        USBDevice.setManufacturerDescriptor("Karakuri");
        USBDevice.setProductDescriptor("Pro Controller 2");
        buildIdentity();

        setNeutralState(_state);

        // The real controller wraps each function in an Interface Association
        // Descriptor; keep that shape
        USBDevice.addInterface(_iadHid);
        _hid.setReportCallback(getReportStatic, setReportStatic);
        if (!_hid.begin()) return false;
        return USBDevice.addInterface(_vendor);
    }

    bool ready() { return _hid.ready(); }

    bool withCdc() const { return _withCdc; }

    // How long the bus has been up without the host showing any sign of being a
    // console (none of the three EP0 vendor requests, no bulk command, no rumble
    // report). 0 once it has, or while not mounted. A PC never sends any of
    // those, which is what tells the two apart.
    uint32_t hostSilentMs() const {
        if (_hostSpoke || !_lastMounted || _lastSuspended) return 0;
        return millis() - _mountedAtMs;
    }

    void setState(const Procon2UsbState &s) { _state = s; }

    void setNeutral() { setNeutralState(_state); }

    bool imuEnabled() const { return _imuEnabled; }

    // The controller's native motion block (length 0x1E or 0x28), forwarded as is
    // in every report until replaced; len 0 = none. nativeCount is only reported
    // in the trace heartbeat
    void setMotion(const uint8_t *data, uint8_t len, uint32_t nativeCount) {
        if (len > sizeof(_motion)) len = 0;
        if (len) memcpy(_motion, data, len);
        _motionLen = len;
        _nativeCount = nativeCount;
    }

    // The 0x09 stream and the trace heartbeat. Call every iteration from loop.
    // (Command replies are sent from the USB task, see pumpCommandChannel.)
    void task() {
        {
            bool m = USBDevice.mounted(), su = USBDevice.suspended();
            if (m != _lastMounted || su != _lastSuspended) {
                _lastMounted = m;
                _lastSuspended = su;
                _mountedAtMs = millis();
                uint8_t d[2] = { (uint8_t)m, (uint8_t)su };
                trace(4, d, sizeof(d));
                if (!m) resetProtocol();
            }
            // Heartbeat: input reports sent and rumble reports received so far.
            // The rumble count over the 5s window gives the console's send cadence
            if (m && !su && (int32_t)(millis() - _lastHbMs) >= 5000) {
                _lastHbMs = millis();
                uint32_t rx = _rumbleCount;
                // ... then the native 0x09 reports received from the controller,
                // the IMU feature state and the motion length being forwarded
                uint32_t nc = _nativeCount;
                uint8_t d[14] = {
                    (uint8_t)(_txCount & 0xFF), (uint8_t)(_txCount >> 8),
                    (uint8_t)(_txCount >> 16), (uint8_t)(_txCount >> 24),
                    (uint8_t)(rx & 0xFF), (uint8_t)(rx >> 8),
                    (uint8_t)(rx >> 16), (uint8_t)(rx >> 24),
                    (uint8_t)(nc & 0xFF), (uint8_t)(nc >> 8),
                    (uint8_t)(nc >> 16), (uint8_t)(nc >> 24),
                    (uint8_t)_imuEnabled, _motionLen };
                trace(5, d, sizeof(d));
            }
        }

        if (!_reportsEnabled || !USBDevice.mounted() || USBDevice.suspended()) return;
        uint32_t nowUs = micros();
        if ((int32_t)(nowUs - _nextSendUs) < 0) return;
        if (!_hid.ready()) return;
        _nextSendUs = nowUs + 4000;   // 250Hz, the genuine wired report rate

        uint8_t p[63] = {};
        p[0] = _counter;
        p[1] = 0x23;   // external power, battery full
        p[2] = _state.buttons[0];
        p[3] = _state.buttons[1];
        p[4] = _state.buttons[2];
        pack12(&p[5], _state.lx, _state.ly);
        pack12(&p[8], _state.rx, _state.ry);
        p[11] = 0x38;
        // [12] NFC state, [13] headset state
        // [14] motion length, [15..] motion data: the controller's own block, once
        // the console has switched the IMU feature on (a real one sends length 0
        // until then)
        if (_imuEnabled && _motionLen) {
            p[14] = _motionLen;
            memcpy(&p[15], _motion, _motionLen);
        }
        if (_hid.sendReport(0x09, p, sizeof(p))) {
            _counter++;
            _txCount++;
        }
    }

    // Rumble samples from the console's report 0x02, per actuator (0 = left,
    // 1 = right). Each 16-byte block is [0x40 | count << 4 | sequence][count x
    // 5-byte sample], a sample playing for 5ms. Over USB the console sends one
    // sample per report every 4-5ms, faster than BLE writes can follow, so the
    // samples are queued here and the BLE side packs up to three per block — the
    // same batching the console itself does over BLE. Returns the number of
    // samples copied to out (5 bytes each, at most 3)
    uint8_t takeRumbleSamples(uint8_t side, uint8_t out[15]) {
        RumbleQueue &q = _rq[side & 1];
        uint8_t n = 0;
        while (n < 3 && q.tail != q.head) {
            memcpy(&out[n * 5], (const void *)q.s[q.tail % RQ_SLOTS], 5);
            q.tail = q.tail + 1;
            n++;
        }
        return n;
    }

    void dropRumbleSamples() {
        _rq[0].tail = _rq[0].head;
        _rq[1].tail = _rq[1].head;
    }

    // True while the console's latest report carried no samples at all (its
    // explicit "silence" block)
    bool rumbleSilent() const { return _rumbleSilent; }

    // Built-in vibration sample the console asked for (command 0x0A/0x02), once per
    // request; latest wins. 0 = stop the sample that is playing
    bool takeVibSample(uint8_t &id) {
        uint32_t seq = _vibSampleSeq;
        if (seq == _vibSampleConsumed) return false;
        id = _vibSample;
        _vibSampleConsumed = seq;
        return true;
    }

    bool takeTrace(TraceEntry &e) {
        if (_trRead == _trWrite) return false;
        e = _trace[_trRead % TRACE_SLOTS];
        _trRead++;
        return true;
    }

    // Called from tud_vendor_control_xfer_cb (USB context)
    bool onVendorControl(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req) {
        if (stage != CONTROL_STAGE_SETUP) return true;
        {
            uint8_t d[8] = { req->bmRequestType, req->bRequest,
                             (uint8_t)(req->wValue & 0xFF), (uint8_t)(req->wValue >> 8),
                             (uint8_t)(req->wIndex & 0xFF), (uint8_t)(req->wIndex >> 8),
                             (uint8_t)(req->wLength & 0xFF), (uint8_t)(req->wLength >> 8) };
            trace(3, d, sizeof(d));
        }
        if (req->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR) return false;
        if (req->bRequest >= 0x02 && req->bRequest <= 0x04) _hostSpoke = true;

        if (req->bmRequestType_bit.direction == TUSB_DIR_IN) {
            switch (req->bRequest) {
                case 0x02:   // device info: firmware tuple + Bluetooth address
                    return tud_control_xfer(rhport, req, _deviceInfo, sizeof(_deviceInfo));
                case 0x03:   // factory data (the block at flash 0x13000), 0xFF padded
                    memset(_ctrlBuf, 0xFF, sizeof(_ctrlBuf));
                    memcpy(_ctrlBuf, _factory, sizeof(_factory));
                    return tud_control_xfer(rhport, req, _ctrlBuf, sizeof(_ctrlBuf));
                default:
                    return false;
            }
        }
        if (req->bRequest == 0x04) {   // host sets its max transfer length: accept
            if (req->wLength == 0) return tud_control_status(rhport, req);
            return tud_control_xfer(rhport, req, _ctrlBuf,
                                    req->wLength < sizeof(_ctrlBuf) ? req->wLength
                                                                    : sizeof(_ctrlBuf));
        }
        return false;
    }

    // Called from tud_vendor_rx_cb / tud_vendor_tx_cb (USB context): a command
    // arrived, or the reply in flight completed
    static void onVendorEvent() {
        if (_instance) _instance->pumpCommandChannel();
    }

    inline static Procon2Usb *_instance = nullptr;

private:
    static constexpr uint8_t TRACE_SLOTS = 64;
    static constexpr uint16_t REPLY_MAX = 160;

    // ---- Descriptor pieces Adafruit_TinyUSB has no class for ----

    // An Interface Association Descriptor for the single interface that follows
    class Iad : public Adafruit_USBD_Interface {
    public:
        explicit Iad(uint8_t cls) : _cls(cls) {}
        uint16_t getInterfaceDescriptor(uint8_t itfnum, uint8_t *buf,
                                        uint16_t bufsize) override {
            if (!buf) return 8;
            if (bufsize < 8) return 0;
            // itfnum is the device's running interface count, i.e. the number the
            // next interface added will get
            const uint8_t d[8] = { 0x08, TUSB_DESC_INTERFACE_ASSOCIATION, itfnum,
                                   0x01, _cls, 0x00, 0x00, 0x00 };
            memcpy(buf, d, sizeof(d));
            return 8;
        }
    private:
        uint8_t _cls;
    };

    // Vendor interface with bulk OUT + bulk IN, served by TinyUSB's vendor class
    class VendorItf : public Adafruit_USBD_Interface {
    public:
        uint16_t getInterfaceDescriptor(uint8_t itfnum_deprecated, uint8_t *buf,
                                        uint16_t bufsize) override {
            (void)itfnum_deprecated;
            const uint16_t len = 8 + 9 + 7 + 7;
            if (!buf) return len;
            if (bufsize < len) return 0;
            const uint8_t itf = TinyUSBDevice.allocInterface(1);
            const uint8_t epOut = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
            epIn = TinyUSBDevice.allocEndpoint(TUSB_DIR_IN);
            const uint8_t d[] = {
                0x08, TUSB_DESC_INTERFACE_ASSOCIATION, itf, 0x01, 0xFF, 0x00, 0x00, 0x00,
                0x09, TUSB_DESC_INTERFACE, itf, 0x00, 0x02, 0xFF, 0x00, 0x00, 0x00,
                0x07, TUSB_DESC_ENDPOINT, epOut, TUSB_XFER_BULK, 0x40, 0x00, 0x00,
                0x07, TUSB_DESC_ENDPOINT, epIn, TUSB_XFER_BULK, 0x40, 0x00, 0x00,
            };
            memcpy(buf, d, sizeof(d));
            return len;
        }
        uint8_t epIn = 0;   // bulk IN address, known once the descriptor is built
    };

    void trace(uint8_t dir, const uint8_t *d, uint8_t n) {
        TraceEntry &e = _trace[_trWrite % TRACE_SLOTS];
        e.ms = millis();
        e.dir = dir;
        if (n > sizeof(e.data)) n = sizeof(e.data);
        e.len = n;
        memcpy(e.data, d, n);
        _trWrite++;
        if ((uint8_t)(_trWrite - _trRead) > TRACE_SLOTS) {
            _trRead = _trWrite - TRACE_SLOTS;   // overflow: drop oldest
        }
    }

    static void setNeutralState(Procon2UsbState &s) {
        memset(&s, 0, sizeof(s));
        s.lx = s.ly = s.rx = s.ry = 2048;
    }

    static void pack12(uint8_t *p, uint16_t x, uint16_t y) {
        p[0] = (uint8_t)(x & 0xFF);
        p[1] = (uint8_t)(((x >> 8) & 0x0F) | ((y & 0x0F) << 4));
        p[2] = (uint8_t)(y >> 4);
    }

    void resetProtocol() {
        _replyLen = 0;
        _replyPending = false;
        _reportsEnabled = true;
        _imuEnabled = false;
    }

    // ---- Identity: Bluetooth address, device info, factory block ----

    void buildIdentity() {
        // Address from the chip ID, locally administered and never multicast (same
        // derivation as the 057E:2009 identity). Display order, MSB first
        const char *id = rp2040.getChipID();
        size_t len = strlen(id);
        memset(_btAddr, 0, sizeof(_btAddr));
        int bi = 5;
        for (int i = (int)len - 1; i >= 0 && bi >= 0; i -= 2) {
            char hex[3] = { (i >= 1) ? id[i - 1] : '0', id[i], 0 };
            _btAddr[bi--] = (uint8_t)strtoul(hex, nullptr, 16);
        }
        _btAddr[0] = (uint8_t)((_btAddr[0] | 0x02) & ~0x01);

        // EP0 device info: [fw 3][0C 00 00 00][dsp 3][address, LSB first]
        _deviceInfo[0] = (uint8_t)(_fw & 0xFF);
        _deviceInfo[1] = (uint8_t)(_fw >> 8);
        _deviceInfo[2] = (uint8_t)(_fw >> 16);
        _deviceInfo[3] = 0x0C;
        _deviceInfo[4] = _deviceInfo[5] = _deviceInfo[6] = 0x00;
        _deviceInfo[7] = (uint8_t)(_dsp & 0xFF);
        _deviceInfo[8] = (uint8_t)(_dsp >> 8);
        _deviceInfo[9] = (uint8_t)(_dsp >> 16);
        for (int i = 0; i < 6; i++) _deviceInfo[10 + i] = _btAddr[5 - i];

        // Factory block @0x13000: serial, VID/PID, variant, colors
        static const uint8_t FACTORY[52] = {
            0x01, 0x00,
            'H', 'E', 'J', '1', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 0x00, 0x00,
            0x7E, 0x05,                 // VID
            0x69, 0x20,                 // PID
            0x01, 0x06, 0x01,
            0x23, 0x23, 0x23,           // body
            0xA0, 0xA0, 0xA0,           // buttons
            0xE6, 0xE6, 0xE6,           // highlight
            0x32, 0x32, 0x32,           // grip
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        };
        memcpy(_factory, FACTORY, sizeof(_factory));
        // Serial digits 5..15 from the address, so two dongles differ
        for (int i = 0; i < 11; i++) {
            _factory[2 + 5 + i] = (uint8_t)('0' + ((_btAddr[i % 6] >> ((i / 6) * 4)) % 10));
        }
    }

    // ---- HID callbacks ----

    static void setReportStatic(uint8_t report_id, hid_report_type_t report_type,
                                uint8_t const *buffer, uint16_t bufsize) {
        (void)report_type;
        if (!_instance || !buffer || bufsize == 0) return;
        Procon2Usb *self = _instance;
        // Over the OUT EP report_id=0 and the ID is the first buffer byte; via
        // SET_REPORT the ID arrives separately
        uint8_t id = report_id;
        if (id == 0) {
            id = buffer[0];
            buffer++;
            bufsize--;
        }
        if (id == 0x02 && bufsize >= 32) {
            bool any = false;
            for (uint8_t side = 0; side < 2; side++) {
                const uint8_t *blk = &buffer[side * 16];
                RumbleQueue &q = self->_rq[side];
                if (!(blk[0] & 0x40)) { q.repeats = 0; continue; }   // block not enabled
                uint8_t cnt = (blk[0] >> 4) & 0x03;
                any = any || cnt;
                // With 1 ms polling the console sends a report every 1.25 ms but
                // only has a new sample every 5 ms, so each one arrives 4 times
                // under consecutive sequence numbers (measured). Queue a repeat
                // only when it is the 5th, 9th... copy, i.e. a sustained value.
                if (cnt == 1) {
                    if (q.repeats && memcmp(q.last, &blk[1], 5) == 0) {
                        if (q.repeats < 4) { q.repeats++; continue; }
                    } else {
                        memcpy(q.last, &blk[1], 5);
                    }
                    q.repeats = 1;
                } else {
                    q.repeats = 0;
                }
                for (uint8_t k = 0; k < cnt; k++) {
                    // Full: drop the oldest so latency stays bounded
                    if ((uint8_t)(q.head - q.tail) >= RQ_SLOTS) q.tail = q.tail + 1;
                    memcpy((void *)q.s[q.head % RQ_SLOTS], &blk[1 + k * 5], 5);
                    q.head = q.head + 1;
                }
            }
            self->_rumbleSilent = !any;
            uint32_t n = self->_rumbleCount + 1;
            self->_rumbleCount = n;
            self->_hostSpoke = true;
            // The first few, then one in 256: enough to read the block contents
            // and the timing without flooding the trace
            if (n <= 6 || (n & 0xFF) == 0) self->trace(6, buffer, 24);
        } else {
            uint8_t d[24] = { id };
            memcpy(&d[1], buffer, bufsize < 23 ? bufsize : 23);
            self->trace(7, d, 24);
        }
    }

    static uint16_t getReportStatic(uint8_t report_id, hid_report_type_t report_type,
                                    uint8_t *buffer, uint16_t reqlen) {
        (void)report_id; (void)report_type; (void)buffer; (void)reqlen;
        return 0;
    }

    // ---- Command channel (vendor bulk) ----

    // Runs in the USB task (the vendor class's RX / TX-complete callbacks), not in
    // loop(): the console gives a reply only a short window before it backs off for
    // ten seconds and retries, and loop() can be tens of milliseconds away while it
    // is busy with the BLE link. (Seen on a Switch 2: with replies sent from loop()
    // the handshake crawled through 10s retries and never reached the calibration
    // reads, which left the sticks dead.)
    void pumpCommandChannel() {
        // Replies go out as one transfer straight from _reply, not through the
        // vendor class's TX FIFO: that FIFO is a single packet deep, and when the
        // first 64 bytes of a longer reply complete before the rest is queued the
        // class appends a zero-length packet, which ends the console's read at 64
        // bytes (the 80-byte flash read reply)
        const uint8_t epIn = _vendor.epIn;
        if (!epIn) return;
        // _reply is the live transfer buffer until the transfer completes; the
        // TX-complete callback brings us back here
        if (usbd_edpt_busy(0, epIn)) return;
        if (_replyPending) {
            sendReply(epIn);
            return;
        }
        while (tud_vendor_available()) {
            uint8_t req[64] = {};
            uint32_t n = tud_vendor_read(req, sizeof(req));
            if (n < 4) continue;
            trace(0, req, (uint8_t)(n < 24 ? n : 24));
            // 0x91 = request, 0x00 = USB transport. Firmware updates are ignored so
            // the console fails the update cleanly instead of waiting on a transfer
            if (req[1] != 0x91 || req[2] != 0x00 || req[0] == 0x0D) continue;

            handleCommand(req);
            trace(1, _reply, (uint8_t)(_replyLen < 24 ? _replyLen : 24));
            _replyPending = true;
            sendReply(epIn);
            return;   // one reply in flight at a time
        }
    }

    void sendReply(uint8_t epIn) {
        if (!usbd_edpt_claim(0, epIn)) return;
        if (usbd_edpt_xfer(0, epIn, _reply, _replyLen, false)) _replyPending = false;
        else usbd_edpt_release(0, epIn);
    }

    void setReply(uint8_t cmd, uint8_t sub, const uint8_t *payload, uint16_t len) {
        if (len > REPLY_MAX - 8) len = REPLY_MAX - 8;
        memset(_reply, 0, 8);
        _reply[0] = cmd;
        _reply[1] = 0x01;   // reply
        _reply[2] = 0x00;   // USB
        _reply[3] = sub;
        _reply[5] = 0xF8;   // ACK
        if (payload && len) memcpy(&_reply[8], payload, len);
        _replyLen = 8 + len;
    }

    static void overlay(uint32_t addr, uint8_t *out, uint16_t len,
                        uint32_t blockAddr, const uint8_t *block, uint16_t blockLen) {
        for (uint16_t i = 0; i < len; i++) {
            uint32_t a = addr + i;
            if (a >= blockAddr && a < blockAddr + blockLen) out[i] = block[a - blockAddr];
        }
    }

    // The "flash" the console reads identity and calibration from. Unmapped
    // addresses read as erased (0xFF), which also means "no user calibration" and
    // "no stored pairings"
    void replyFlashRead(const uint8_t *req) {
        // IMU factory calibration and the per-stick parameter block, as captured
        // from a retail unit (ndeadly's dump / GP2040-CE's tables)
        static const uint8_t F13040[16] = {
            0x85, 0x2E, 0xEC, 0x41, 0x49, 0xEC, 0x20, 0xBC,
            0xC5, 0x5D, 0x3F, 0xBC, 0xAD, 0x11, 0x42, 0x3B,
        };
        // Stick block: 40 bytes of model parameters, then at +0x28 the calibration
        // as three packed 12-bit pairs: center, then the two travel extents.
        // Ours is center 2048 / travel 1400 on both axes, matching what the dongle
        // sends (re-centered to 2048; same numbers as the 057E:2009 identity)
        static const uint8_t STICK[49] = {
            0x01, 0xAD, 0xD9, 0x9A, 0x55, 0x56, 0x65, 0xA0, 0x00, 0x0A, 0xA0, 0x00,
            0x0A, 0xE2, 0x20, 0x0E, 0xE2, 0x20, 0x0E, 0x9A, 0xAD, 0xD9, 0x9A, 0xAD,
            0xD9, 0x0A, 0xA5, 0x50, 0x0A, 0xA5, 0x50, 0x2F, 0xF6, 0x62, 0x2F, 0xF6,
            0x62, 0x0A, 0xFF, 0xFF,
            0x00, 0x08, 0x80,   // center 2048, 2048
            0x78, 0x85, 0x57,   // 1400, 1400
            0x78, 0x85, 0x57,   // 1400, 1400
        };
        static const uint8_t F13100[24] = {
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0xFE, 0xD2, 0x7E, 0xBD, 0x33, 0x8A, 0xBE, 0xBE, 0xAA, 0x82, 0x20, 0x41,
        };

        uint8_t len = req[8];
        if (len > 0x40) len = 0x40;
        uint32_t addr = (uint32_t)req[12] | ((uint32_t)req[13] << 8) |
                        ((uint32_t)req[14] << 16) | ((uint32_t)req[15] << 24);
        uint8_t payload[8 + 0x40] = {};
        payload[0] = len;
        memcpy(&payload[4], &req[12], 4);
        uint8_t *data = &payload[8];
        memset(data, 0xFF, len);
        overlay(addr, data, len, 0x13000, _factory, sizeof(_factory));
        overlay(addr, data, len, 0x13040, F13040, sizeof(F13040));
        overlay(addr, data, len, 0x13080, STICK, sizeof(STICK));
        overlay(addr, data, len, 0x130C0, STICK, sizeof(STICK));
        overlay(addr, data, len, 0x13100, F13100, sizeof(F13100));
        setReply(0x02, req[3], payload, 8 + len);
    }

    static void aesEcbEncrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]) {
        // One block of CBC with a zero IV is ECB
        br_aes_ct_cbcenc_keys ctx;
        uint8_t iv[16] = {};
        br_aes_ct_cbcenc_init(&ctx, key, 16);
        memcpy(out, in, 16);
        br_aes_ct_cbcenc_run(&ctx, iv, out, 16);
    }

    // Bluetooth pairing, run by the console over USB. All 16-byte values are
    // byte-reversed on the wire
    void replyPairing(const uint8_t *req) {
        // B1, the controller-side key half: a public constant
        // (5CF6EE792CDF05E1BA2B6325C41A5F10), stored reversed
        static const uint8_t DEVICE_KEY[16] = {
            0x10, 0x5F, 0x1A, 0xC4, 0x25, 0x63, 0x2B, 0xBA,
            0xE1, 0x05, 0xDF, 0x2C, 0x79, 0xEE, 0xF6, 0x5C,
        };
        switch (req[3]) {
            case 0x01: {   // address exchange: host addresses in, ours out
                uint8_t payload[9] = { 0x01, 0x04, 0x01 };
                for (int i = 0; i < 6; i++) payload[3 + i] = _btAddr[5 - i];
                setReply(0x15, req[3], payload, sizeof(payload));
                break;
            }
            case 0x02: {   // challenge: reply AES128(LTK, challenge)
                uint8_t challenge[16];
                for (int i = 0; i < 16; i++) challenge[i] = req[24 - i];
                uint8_t payload[17] = { 0x01 };
                aesEcbEncrypt(_ltk, challenge, &payload[1]);
                setReply(0x15, req[3], payload, sizeof(payload));
                break;
            }
            case 0x03: {   // finalize
                const uint8_t payload[1] = { 0x01 };
                setReply(0x15, req[3], payload, sizeof(payload));
                break;
            }
            case 0x04: {   // key exchange: LTK = host half XOR ours
                for (int i = 0; i < 16; i++) _ltk[i] = req[24 - i] ^ DEVICE_KEY[i];
                uint8_t payload[17] = { 0x01 };
                for (int i = 0; i < 16; i++) payload[1 + i] = DEVICE_KEY[15 - i];
                setReply(0x15, req[3], payload, sizeof(payload));
                break;
            }
            default:
                setReply(0x15, req[3], nullptr, 0);
                break;
        }
    }

    void handleCommand(const uint8_t *req) {
        _hostSpoke = true;
        const uint8_t cmd = req[0];
        const uint8_t sub = req[3];

        switch (cmd) {
            case 0x01:   // NFC
                if (sub == 0x0C) {
                    const uint8_t p[] = { 0x61, 0x12, 0x50, 0x10 };
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x05) {
                    uint8_t p[61] = { 0x09, 0x00, 0x00, 0x00, 0x01, 0x01, 0x02, 0x00, 0x07 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x02:   // flash memory
                if (sub == 0x01 || sub == 0x04) {
                    replyFlashRead(req);
                } else if (sub == 0x02) {
                    setReply(cmd, sub, &req[8], 8);
                } else if (sub == 0x03) {
                    const uint8_t p[4] = {};
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x05) {   // write: acknowledged, not stored
                    uint8_t p[8] = {};
                    memcpy(&p[4], &req[12], 4);
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x03:   // init
                if (sub == 0x07) {          // store pairing info
                    for (int i = 0; i < 16; i++) _ltk[i] = req[29 - i];
                    setReply(cmd, sub, nullptr, 0);
                } else if (sub == 0x0D) {   // init USB
                    _reportsEnabled = true;
                    const uint8_t p[] = { 0x01, 0x00, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x0F) {
                    const uint8_t p[] = { 0x05, 0x00, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x07:
                if (sub == 0x01) {
                    const uint8_t p[] = { 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x08: {   // charging grip
                uint8_t grip[68];
                memset(grip, 0xFF, sizeof(grip));
                memset(grip, 0x00, 4);
                memcpy(&grip[4], _factory, 25);   // header, serial, VID/PID, variant
                if (sub == 0x01) setReply(cmd, sub, grip, 36);
                else if (sub == 0x03) setReply(cmd, sub, grip, 68);
                else setReply(cmd, sub, nullptr, 0);
                break;
            }

            case 0x0A:   // vibration (preset playback etc.; the stream is report 0x02)
                if (sub == 0x02) {
                    // Play a built-in sample (connection click, system UI
                    // feedback): the controller holds the waveforms, so the id is
                    // handed to the BLE side rather than arriving in report 0x02
                    _vibSample = req[8];
                    _vibSampleSeq = _vibSampleSeq + 1;
                    const uint8_t p[] = { req[8], 0x00, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x0B:   // battery
                if (sub == 0x03) {
                    const uint8_t p[] = { 0xA5, 0x0E, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x04) {
                    const uint8_t p[] = { 0x34, 0x00, 0x83, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x06) {
                    const uint8_t p[] = { 0x11, 0x00, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x0C:   // features
                if (sub == 0x01) {
                    uint8_t p[12] = {};
                    if (req[8] & 0x01) p[4] = 0x07;   // buttons
                    if (req[8] & 0x02) p[5] = 0x07;   // sticks
                    if (req[8] & 0x04) p[6] = 0x01;   // IMU
                    if (req[8] & 0x80) p[7] = 0x01;   // magnetometer
                    if (req[8] & 0x10) p[8] = 0x01;   // mouse
                    if (req[8] & 0x20) p[9] = 0x03;   // rumble
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    if (sub == 0x02 && (req[8] & 0x01) && (req[8] & 0x02)) _reportsEnabled = true;
                    else if (sub == 0x03) _reportsEnabled = false;
                    // 0x04 enables the features in the mask, 0x05 disables them;
                    // bit 2 is the IMU
                    if (sub == 0x04 && (req[8] & 0x04)) _imuEnabled = true;
                    else if (sub == 0x05 && (req[8] & 0x04)) _imuEnabled = false;
                    const uint8_t p[4] = {};
                    if (sub >= 0x02 && sub <= 0x05) setReply(cmd, sub, p, sizeof(p));
                    else setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x10:   // firmware info: the configurable tuple (type 0x02 = Pro)
                if (sub == 0x01) {
                    const uint8_t p[] = {
                        (uint8_t)(_fw & 0xFF), (uint8_t)(_fw >> 8), (uint8_t)(_fw >> 16),
                        0x02, 0x0C, 0x00, 0x00, 0x00,
                        (uint8_t)(_dsp & 0xFF), (uint8_t)(_dsp >> 8), (uint8_t)(_dsp >> 16),
                        0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x11:
                if (sub == 0x01) {
                    const uint8_t p[] = { 0x01, 0x00, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x03) {
                    const uint8_t p[] = {
                        0x01, 0x20, 0x03, 0x00, 0x00, 0x0A, 0xE8, 0x1C, 0x3B, 0x79,
                        0x7D, 0x8B, 0x3A, 0x0A, 0xE8, 0x9C, 0x42, 0x58, 0xA0, 0x0B,
                        0x42, 0x0A, 0xE8, 0x9C, 0x41, 0x58, 0xA0, 0x0B, 0x41 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x13:
                if (sub == 0x01) {
                    const uint8_t p[] = { 0x01, 0x00, 0x00, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x15:
                replyPairing(req);
                break;

            case 0x16:
                if (sub == 0x01) {
                    uint8_t p[0x18] = {};
                    p[12] = 0x7C;
                    p[13] = 0x06;
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            case 0x18:
                if (sub == 0x01) {
                    const uint8_t p[] = { 0x00, 0x00, 0x40, 0xF0, 0x00, 0x00, 0x60, 0x00 };
                    setReply(cmd, sub, p, sizeof(p));
                } else if (sub == 0x03) {
                    const uint8_t p[] = { req[8] };
                    setReply(cmd, sub, p, sizeof(p));
                } else {
                    setReply(cmd, sub, nullptr, 0);
                }
                break;

            default:   // 0x09 player LEDs and anything unknown: bare ACK
                setReply(cmd, sub, nullptr, 0);
                break;
        }
    }

    Adafruit_USBD_HID _hid;
    Iad _iadHid{0x03};
    VendorItf _vendor;

    Procon2UsbState _state = {};
    uint32_t _fw = DEFAULT_FW;
    uint32_t _dsp = DEFAULT_DSP;
    uint8_t _btAddr[6] = {};
    uint8_t _deviceInfo[16] = {};
    uint8_t _factory[52] = {};
    uint8_t _ctrlBuf[64] = {};
    uint8_t _ltk[16] = {};

    uint8_t _counter = 0;
    uint32_t _nextSendUs = 0;
    bool _reportsEnabled = true;
    volatile bool _imuEnabled = false;
    uint8_t _motion[40] = {};
    uint8_t _motionLen = 0;
    uint32_t _nativeCount = 0;

    // Reply in flight on the bulk IN endpoint
    uint8_t _reply[REPLY_MAX] = {};
    uint16_t _replyLen = 0;
    bool _replyPending = false;

    // Latest rumble blocks (written in USB context under a seqlock)
    // Single producer (USB task) / single consumer (loop) per actuator. 8 slots
    // = 40ms of samples
    static constexpr uint8_t RQ_SLOTS = 8;
    struct RumbleQueue {
        volatile uint8_t s[RQ_SLOTS][5];
        volatile uint8_t head;
        volatile uint8_t tail;
        uint8_t last[5];     // USB-task only: the sample last queued...
        uint8_t repeats;     // ...and how many copies of it have arrived (0 = none)
    };
    RumbleQueue _rq[2] = {};
    volatile bool _rumbleSilent = true;
    volatile uint32_t _rumbleCount = 0;
    volatile uint8_t _vibSample = 0;
    volatile uint32_t _vibSampleSeq = 0;
    uint32_t _vibSampleConsumed = 0;

    TraceEntry _trace[TRACE_SLOTS] = {};
    volatile uint8_t _trRead = 0;
    volatile uint8_t _trWrite = 0;

    bool _withCdc = true;
    volatile bool _hostSpoke = false;
    uint32_t _mountedAtMs = 0;
    bool _lastMounted = false;
    bool _lastSuspended = false;
    uint32_t _lastHbMs = 0;
    uint32_t _txCount = 0;
};

// Vendor-type control requests on EP0. A strong definition here replaces the weak
// one in Adafruit_USBD_WebUSB.cpp (which only serves WebUSB and is unused); with
// any other USB identity there is no instance and the request stalls as before.
extern "C" void tud_vendor_rx_cb(uint8_t idx, const uint8_t *buffer, uint32_t bufsize) {
    (void)idx; (void)buffer; (void)bufsize;
    Procon2Usb::onVendorEvent();
}

extern "C" void tud_vendor_tx_cb(uint8_t idx, uint32_t sent_bytes) {
    (void)idx; (void)sent_bytes;
    Procon2Usb::onVendorEvent();
}

extern "C" bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                           tusb_control_request_t const *request) {
    if (!Procon2Usb::_instance) return false;
    return Procon2Usb::_instance->onVendorControl(rhport, stage, request);
}
