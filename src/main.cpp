/*
    Yeelight Remote → ESP32 → Insta360 BLE Bridge
    ================================================
    Listens for Yeelight YLK01L remote advertisement packets (no pairing needed),
    detects button presses, and forwards the corresponding command to an
    Insta360 camera connected over BLE.

    The ESP32 advertises as "Insta360 GPS Remote" and the Insta360 camera
    connects to it just like a real GPS remote.

    Button mapping (Yeelight YLK01L):
      0x04 → Shutter / Record start+stop
      0x01 → Switch mode
      0x02 → Toggle screen
      0x03 → Sleep / Power off camera
      0x05 → Shutter (second shutter button)

    Yeelight advertisement packet format (Svc Data):
      50 30 53 01 [SEQ] [MAC x6 reversed] 01 10 03 [BTN] 00 00
      Button byte is at index 14 of the service data field.
*/

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

// ── Yeelight remote ────────────────────────────────────────────────
#define YEELIGHT_MAC    "xx:xx:xx:xx:xx:xx"  // <-- your Yeelight remote's BLE MAC
#define BTN_IDLE        0x00

// ── Camera name — last 6 chars become the wake payload ─────────────
#define CAMERA_NAME     "X5 XXXXXX"  // <-- your camera's name (last 6 chars = wake payload)
#define WAKE_DURATION_MS 3000

// ── Insta360 GPS Remote BLE identity ───────────────────────────────
#define GPS_SERVICE_UUID       "0000ce80-0000-1000-8000-00805f9b34fb"
#define GPS_WRITE_CHAR_UUID    "0000ce81-0000-1000-8000-00805f9b34fb"
#define GPS_NOTIFY_CHAR_UUID   "0000ce82-0000-1000-8000-00805f9b34fb"
#define GPS_READ_CHAR_UUID     "0000ce83-0000-1000-8000-00805f9b34fb"

// Secondary service — required for camera to recognise device as valid remote
#define SEC_SERVICE_UUID  "0000D0FF-3C17-D293-8E48-14FE2E4DA212"

// ── Insta360 command payloads ───────────────────────────────────────
static uint8_t SHUTTER_CMD[]     = {0xFC, 0xEF, 0xFE, 0x86, 0x00, 0x03, 0x01, 0x02, 0x00};
static uint8_t MODE_CMD[]        = {0xFC, 0xEF, 0xFE, 0x86, 0x00, 0x03, 0x01, 0x01, 0x00};
static uint8_t SCREEN_CMD[]      = {0xFC, 0xEF, 0xFE, 0x86, 0x00, 0x03, 0x01, 0x00, 0x00};
static uint8_t POWER_OFF_CMD[]   = {0xFC, 0xEF, 0xFE, 0x86, 0x00, 0x03, 0x01, 0x00, 0x03};

// ── Hardware ────────────────────────────────────────────────────────
#define LED_PIN 5

// ── BLE state ───────────────────────────────────────────────────────
BLEServer          *pServer              = nullptr;
BLECharacteristic  *pNotifyCharacteristic = nullptr;
BLEScan            *pBLEScan             = nullptr;
bool                deviceConnected      = false;
bool                oldDeviceConnected   = false;

// ── Wake state ──────────────────────────────────────────────────────
volatile bool       doWake               = false;
bool                wakeMode             = false;
unsigned long       wakeStartMs          = 0;
uint8_t             wakePayload[6];

// ── Button state ────────────────────────────────────────────────────
uint8_t lastSeq = 0xFF;

// ── Wake payload (ASCII of last 6 chars of CAMERA_NAME) ─────────────
void extractWakePayload() {
    const char *name = CAMERA_NAME;
    int len = strlen(name);
    const char *tail = (len >= 6) ? name + len - 6 : name;
    for (int i = 0; i < 6; i++)
        wakePayload[i] = (i < (int)strlen(tail)) ? (uint8_t)tail[i] : 0x00;
    Serial.printf("[WAKE] Payload: %02X %02X %02X %02X %02X %02X\n",
                  wakePayload[0], wakePayload[1], wakePayload[2],
                  wakePayload[3], wakePayload[4], wakePayload[5]);
}

// ── Advertising helpers (call ONLY from loop, never from BLE callbacks) ──
void setNormalAdvertising() {
    BLEDevice::stopAdvertising();
    delay(50);

    BLEAdvertising *pAdv = BLEDevice::getAdvertising();
    BLEAdvertisementData adData;
    adData.setName("Insta360 GPS Remote");
    adData.setCompleteServices(BLEUUID(GPS_SERVICE_UUID));
    pAdv->setAdvertisementData(adData);
    pAdv->setScanResponse(true);
    pAdv->setMinPreferred(0x06);
    BLEDevice::startAdvertising();

    wakeMode = false;
    Serial.println("[BLE] Normal advertising.");
}

void setWakeAdvertising() {
    BLEDevice::stopAdvertising();
    delay(100);

    // 26-byte iBeacon manufacturer data (marcelpallares format)
    uint8_t mfr[26] = {};
    mfr[0]  = 0x4C; mfr[1]  = 0x00;  // Apple company ID
    mfr[2]  = 0x02; mfr[3]  = 0x15;  // iBeacon type
    mfr[4]  = 0x09; mfr[5]  = 0x4F;  // iBeacon UUID
    mfr[6]  = 0x52; mfr[7]  = 0x42;
    mfr[8]  = 0x49; mfr[9]  = 0x54;
    mfr[10] = 0x09; mfr[11] = 0xFF;
    mfr[12] = 0x0F; mfr[13] = 0x00;
    memcpy(&mfr[14], wakePayload, 6);  // camera-specific bytes
    mfr[20] = 0x00; mfr[21] = 0x00;  // Major
    mfr[22] = 0x00; mfr[23] = 0x00;  // Minor
    mfr[24] = 0xE4; mfr[25] = 0x01;  // TX Power + extra

    std::string mfgStr((char*)mfr, 26);
    BLEAdvertisementData adData;
    adData.setManufacturerData(mfgStr);
    adData.setName("Insta360 GPS Remote");

    BLEAdvertising *pAdv = BLEDevice::getAdvertising();
    pAdv->setAdvertisementData(adData);
    pAdv->setScanResponse(false);
    pAdv->setMinPreferred(0x0);
    BLEDevice::startAdvertising();

    wakeMode    = true;
    wakeStartMs = millis();
    Serial.println("[WAKE] Wake advertising started (3s).");
}

// ── Helpers ─────────────────────────────────────────────────────────
void sendCommand(uint8_t *cmd, size_t len, const char *name) {
    if (!deviceConnected) {
        Serial.printf("[CMD] %s — not connected, skipped.\n", name);
        return;
    }
    Serial.printf("[CMD] %s\n", name);
    digitalWrite(LED_PIN, HIGH);
    pNotifyCharacteristic->setValue(cmd, len);
    pNotifyCharacteristic->notify();
    delay(80);
    digitalWrite(LED_PIN, LOW);
}

void handleButton(uint8_t btn) {
    switch (btn) {
        case 0x00: sendCommand(SHUTTER_CMD,   sizeof(SHUTTER_CMD),   "SHUTTER");      break;
        case 0x04: sendCommand(MODE_CMD,       sizeof(MODE_CMD),       "SWITCH MODE"); break;
        case 0x02: sendCommand(SCREEN_CMD,     sizeof(SCREEN_CMD),     "SCREEN OFF");  break;
        case 0x01: sendCommand(POWER_OFF_CMD,  sizeof(POWER_OFF_CMD),  "SLEEP");       break;
        default:   break;
    }
}

// ── BLE Server callbacks ────────────────────────────────────────────
class ServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer *pSrv) {
        deviceConnected = true;
        Serial.println("[BLE] Insta360 camera connected.");
        BLEDevice::startAdvertising();
    }
    void onDisconnect(BLEServer *pSrv) {
        deviceConnected = false;
        Serial.println("[BLE] Camera disconnected.");
    }
};

// ── BLE Scanner — watches Yeelight advertisement packets ────────────
class YeelightScanCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice dev) {
        if (dev.getAddress().toString() != YEELIGHT_MAC) return;
        if (!dev.haveServiceData()) return;

        std::string svcData = dev.getServiceData();
        // Packet must be at least 15 bytes and start with 50 30 (action packet)
        if (svcData.size() < 15) return;
        if ((uint8_t)svcData[0] != 0x50 || (uint8_t)svcData[1] != 0x30) return;

        uint8_t seq = (uint8_t)svcData[4];
        uint8_t btn = (uint8_t)svcData[14];

        // Trigger on any new sequence number (includes button 0 = 0x00)
        if (seq != lastSeq) {
            lastSeq = seq;
            Serial.printf("[YEE] Button 0x%02X (seq 0x%02X)\n", btn, seq);
            if (deviceConnected) {
                handleButton(btn);
            } else {
                doWake = true;  // handled in loop()
            }
        }
    }
};

// ── Setup ───────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Yeelight → Insta360 BLE Bridge ===");
    Serial.printf("[CFG] Camera: %s\n", CAMERA_NAME);

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    extractWakePayload();

    BLEDevice::init("Insta360 GPS Remote");
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());

    // ── Primary service (ce80) ──
    BLEService *pPrimary = pServer->createService(GPS_SERVICE_UUID);

    pPrimary->createCharacteristic(GPS_WRITE_CHAR_UUID,
                                   BLECharacteristic::PROPERTY_WRITE);

    pNotifyCharacteristic = pPrimary->createCharacteristic(
        GPS_NOTIFY_CHAR_UUID,
        BLECharacteristic::PROPERTY_NOTIFY);
    pNotifyCharacteristic->addDescriptor(new BLE2902());

    BLECharacteristic *pReadChar = pPrimary->createCharacteristic(
        GPS_READ_CHAR_UUID, BLECharacteristic::PROPERTY_READ);
    uint16_t readVal = 0x0201;
    pReadChar->setValue(readVal);

    pPrimary->start();

    // ── Secondary service (D0FF) — needed for camera recognition ──
    BLEService *pSecondary = pServer->createService(SEC_SERVICE_UUID);
    pSecondary->createCharacteristic("ffd1", BLECharacteristic::PROPERTY_WRITE);
    pSecondary->createCharacteristic("ffd2", BLECharacteristic::PROPERTY_READ);

    BLECharacteristic *c3 = pSecondary->createCharacteristic("ffd3", BLECharacteristic::PROPERTY_READ);
    uint32_t v3 = 0x301e9001; c3->setValue(v3);

    BLECharacteristic *c4 = pSecondary->createCharacteristic("ffd4", BLECharacteristic::PROPERTY_READ);
    uint32_t v4 = 0x18002001; c4->setValue(v4);

    pSecondary->createCharacteristic("ffd5", BLECharacteristic::PROPERTY_READ);
    pSecondary->createCharacteristic("ffd8", BLECharacteristic::PROPERTY_WRITE);
    pSecondary->createCharacteristic("fff1", BLECharacteristic::PROPERTY_READ);
    pSecondary->createCharacteristic("fff2", BLECharacteristic::PROPERTY_WRITE);
    pSecondary->createCharacteristic("ffe0", BLECharacteristic::PROPERTY_READ);
    pSecondary->start();

    // ── Advertising ──
    BLEAdvertising *pAdv = BLEDevice::getAdvertising();
    pAdv->addServiceUUID(GPS_SERVICE_UUID);
    pAdv->addServiceUUID(SEC_SERVICE_UUID);
    pAdv->setScanResponse(true);
    pAdv->setMinPreferred(0x06);
    pAdv->setMinPreferred(0x12);
    BLEDevice::startAdvertising();
    Serial.println("[BLE] Advertising as Insta360 GPS Remote...");

    // ── Scanner for Yeelight remote ──
    pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new YeelightScanCallbacks(), true); // true = keep duplicates
    pBLEScan->setActiveScan(true);
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);
    pBLEScan->start(0, nullptr, false); // 0 = continuous, non-blocking
    Serial.printf("[YEE] Listening for remote %s...\n", YEELIGHT_MAC);
}

// ── Loop ────────────────────────────────────────────────────────────
void loop() {
    // ── Connection state transitions ──
    if (deviceConnected && !oldDeviceConnected) {
        // Camera just connected — cancel any pending wake
        wakeMode = false;
        doWake   = false;
        oldDeviceConnected = true;
        Serial.println("[BLE] Camera ready.");
    }
    if (!deviceConnected && oldDeviceConnected) {
        delay(500);
        setNormalAdvertising();
        oldDeviceConnected = false;
    }

    // ── Wake: start iBeacon when button pressed while disconnected ──
    if (doWake && !wakeMode && !deviceConnected) {
        doWake = false;
        setWakeAdvertising();
    }

    // ── Wake: revert to normal after 3s ──
    if (wakeMode && (millis() - wakeStartMs >= WAKE_DURATION_MS)) {
        Serial.println("[WAKE] Done.");
        setNormalAdvertising();
    }

    delay(50);
}
