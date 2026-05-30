
#include <WiFi.h>
#include <PubSubClient.h>
#include <MFRC522.h>
#include <SPI.h>
#include <SD.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <RTClib.h>

#define RFID_SCK     18
#define RFID_MISO    19
#define RFID_MOSI    23
#define RFID_SS       5
#define RFID_RST      4

#define SD_SCK       14
#define SD_MISO      13
#define SD_MOSI      27
#define SD_CS        15

#define BUZZER_PIN 26
#define BUZZER_RES 8
#define I2C_SDA      21
#define I2C_SCL      22

#define LED_GREEN    33 
#define LED_RED      25 

const char* WIFI_SSID     = "vivo 1902";
const char* WIFI_PASSWORD = "12345678";
const char* MQTT_BROKER   = "192.168.43.212";
const int   MQTT_PORT     = 1883;

const char* MQTT_CLIENT   = "ESP32_GKKD_001";
const char* TOPIC_SCAN     = "gkkd/rfid/scan";
const char* TOPIC_STATUS   = "gkkd/rfid/status";
const char* TOPIC_SYNC     = "gkkd/rfid/sync";
const char* TOPIC_TIMESYNC = "gkkd/rfid/timesync";  // sinkronisasi waktu dari server

const unsigned long DEBOUNCE_MS      = 1500;
const unsigned long WAIT_TIMEOUT_MS  = 5000;
const unsigned long LCD_RESULT_MS    = 2500;
const unsigned long LED_DURATION_MS  = 800;   
const unsigned long SYNC_INTERVAL_MS = 6000;
const unsigned long WIFI_TIMEOUT_MS  = 12000;
const unsigned long MQTT_RETRY_MS    = 4000;

#define OFFLINE_FILE   "/offline.csv"
#define SYNC_FLAG_FILE "/sync.txt"

LiquidCrystal_I2C lcd(0x27, 16, 2);
MFRC522           rfid(RFID_SS, RFID_RST);

SPIClass spiSD(HSPI);

RTC_DS3231   rtc;
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

enum SystemState {
    STATE_STANDBY, STATE_PROCESSING, STATE_SHOW_RESULT,
    STATE_OFFLINE_STANDBY, STATE_OFFLINE_SAVED
};
SystemState sysState = STATE_STANDBY;

String        lastUID      = "";
String        currentUID   = "";
unsigned long lastScanTime = 0;
unsigned long waitStart    = 0;
unsigned long publishedAt  = 0;
unsigned long stateTimer   = 0;
unsigned long lastSyncCheck= 0;
bool          sdAvailable  = false;
bool          rtcAvailable = false;
bool          wasOffline   = false;
bool          isSyncing    = false;

static portMUX_TYPE flagMux       = portMUX_INITIALIZER_UNLOCKED;
volatile bool       flagRespReady = false;
char                rxPayload[768];

struct Led {
    unsigned long offAt = 0;  
} ledG, ledR;

void ledSuccess() {                      
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_RED,   LOW);
    ledG.offAt = millis() + LED_DURATION_MS;
    ledR.offAt = 0;
}

void ledError() {                        
    digitalWrite(LED_RED,   HIGH);
    digitalWrite(LED_GREEN, LOW);
    ledR.offAt = millis() + LED_DURATION_MS;
    ledG.offAt = 0;
}

void ledOff() {
    digitalWrite(LED_GREEN, LOW);
    digitalWrite(LED_RED,   LOW);
    ledG.offAt = 0;
    ledR.offAt = 0;
}

void ledTick() {                         
    unsigned long now = millis();
    if (ledG.offAt > 0 && now >= ledG.offAt) { digitalWrite(LED_GREEN, LOW); ledG.offAt = 0; }
    if (ledR.offAt > 0 && now >= ledR.offAt) { digitalWrite(LED_RED,   LOW); ledR.offAt = 0; }
}

struct Buzzer {
    bool active = false;
    int reps = 0;
    unsigned long next = 0;
    bool state = false;

    int freq = 0;
    int duration = 0;
} buz;

void buzScan() {
    buz.active = true;
    buz.reps = 1;
    buz.freq = 2000;
    buz.duration = 80;
    buz.state = true;
    buz.next = millis();
}
void buzSuccess() {
    buz.active = true;
    buz.reps = 2;
    buz.freq = 2500;
    buz.duration = 80;
    buz.state = true;
    buz.next = millis();
}

void buzError() {
    buz.active = true;
    buz.reps = 1;
    buz.freq = 1200;
    buz.duration = 800;
    buz.state = true;
    buz.next = millis();
}

void buzTick() {
    if (!buz.active) return;
    if (millis() < buz.next) return;

    if (buz.state) {

        // ON
        ledcWriteTone(BUZZER_PIN, buz.freq);

        buz.next = millis() + buz.duration;
        buz.state = false;
    } 
    else {

        // OFF
        ledcWriteTone(BUZZER_PIN, 0);

        if (buz.reps <= 0) {
            buz.active = false;
            return;
        }

        buz.reps--;
        buz.next = millis() + 80;
        buz.state = true;
    }
}

void lcdShow(const char* r1, const char* r2="") {
    lcd.clear();
    lcd.setCursor(0,0); lcd.print(r1);
    lcd.setCursor(0,1); lcd.print(r2);
}

void lcdSetState(SystemState s, unsigned long dur=0) {
    sysState   = s;
    stateTimer = dur ? millis()+dur : 0;
    switch(s) {
        case STATE_STANDBY:         lcdShow("SILAKAN TAP",    "KARTU ANDA");     break;
        case STATE_PROCESSING:      lcdShow("MEMPROSES...",   currentUID.c_str()); break;
        case STATE_OFFLINE_STANDBY: lcdShow("[OFFLINE MODE]", "TAP KARTU ANDA"); break;
        case STATE_OFFLINE_SAVED:   lcdShow("DATA TERSIMPAN", "MODE OFFLINE");   break;
        default: break;
    }
}

String getTimestamp() {
    if (!rtcAvailable) {
        char b[20]; snprintf(b,sizeof(b),"T+%lus",millis()/1000UL); return b;
    }
    DateTime now = rtc.now(); char b[20];
    snprintf(b,sizeof(b),"%04d-%02d-%02d %02d:%02d:%02d",
        now.year(),now.month(),now.day(),
        now.hour(),now.minute(),now.second());
    return b;
}

bool sdInit() {
    bool ok = SD.begin(SD_CS, spiSD, 4000000);
    Serial.printf("[SD] Init %s\n", ok ? "OK" : "GAGAL");
    return ok;
}

bool sdHasPendingSync() {
    if (!sdAvailable) return false;
    return SD.exists(SYNC_FLAG_FILE);
}

void sdSaveOffline(const String& uid, const String& ts) {
    if (!sdAvailable) {
        sdAvailable = sdInit();
        if (!sdAvailable) { lcdShow("SD ERROR","DATA TDK SIMPAN"); return; }
    }
    File f = SD.open(OFFLINE_FILE, FILE_APPEND);
    if (!f) {
        Serial.println("[SD] Gagal buka file");
        lcdShow("SD ERROR","CEK MODUL SD");
        return;
    }
    f.printf("%s,%s\n", uid.c_str(), ts.c_str());
    f.close();

    File flag = SD.open(SYNC_FLAG_FILE, FILE_WRITE);
    if (flag) { flag.print("1"); flag.close(); }

    Serial.printf("[SD] Simpan: %s @ %s\n", uid.c_str(), ts.c_str());
}

void sdSyncToMQTT() {
    if (!sdAvailable || !mqtt.connected()) return;
    if (!SD.exists(OFFLINE_FILE)) {
        SD.remove(SYNC_FLAG_FILE); return;
    }

    Serial.println("[SYNC] Mulai...");
    isSyncing = true;
    lcdShow("SINKRONISASI","DATA OFFLINE...");

    const int MAX_REC = 100;
    String uids[MAX_REC], tss[MAX_REC]; int count = 0;

    File f = SD.open(OFFLINE_FILE, FILE_READ);
    if (!f) { isSyncing = false; return; }
    while (f.available() && count < MAX_REC) {
        String line = f.readStringUntil('\n'); line.trim();
        if (!line.length()) continue;
        int c = line.indexOf(','); if (c < 0) continue;
        uids[count] = line.substring(0, c);
        tss[count]  = line.substring(c+1);
        count++;
    }
    f.close();

    int countOK = 0; bool allOK = true;
    for (int i = 0; i < count; i++) {
        mqtt.loop(); buzTick();
        if (!mqtt.connected()) { allOK = false; break; }
        StaticJsonDocument<192> doc;
        doc["uid"] = uids[i]; doc["timestamp"] = tss[i]; doc["source"] = "offline_sync";
        char buf[192]; serializeJson(doc, buf);
        if (!mqtt.publish(TOPIC_SYNC, buf)) { allOK = false; break; }
        countOK++;
        Serial.printf("[SYNC] %d/%d\n", countOK, count);
        unsigned long t = millis();
        while (millis()-t < 150) { mqtt.loop(); buzTick(); delay(5); }
    }

    if (allOK && countOK == count) {
        SD.remove(OFFLINE_FILE);
        SD.remove(SYNC_FLAG_FILE);
        char r2[17]; snprintf(r2,sizeof(r2),"%d terkirim",countOK);
        lcdShow("SYNC BERHASIL",r2);
        Serial.printf("[SYNC] Selesai %d data\n", countOK);
    } else {
        lcdShow("SYNC SEBAGIAN","Coba lagi nanti");
        Serial.printf("[SYNC] %d/%d\n", countOK, count);
    }

    unsigned long t = millis();
    while (millis()-t < 2000) { mqtt.loop(); buzTick(); delay(10); }
    isSyncing = false;
}

void connectWiFi() {
    if (WiFi.status() == WL_CONNECTED) return;
    static bool started = false;
    static unsigned long startMs = 0;
    if (!started) {
        WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        started = true; startMs = millis();
        Serial.println("[WiFi] Mencoba..."); return;
    }
    if (WiFi.status() == WL_CONNECTED) {
        started = false;
        Serial.println("[WiFi] "+WiFi.localIP().toString()); return;
    }
    if (millis()-startMs >= WIFI_TIMEOUT_MS) {
        started = false; WiFi.disconnect();
        Serial.println("[WiFi] Timeout");
    }
}

bool connectMQTT() {
    if (mqtt.connected()) return true;
    if (WiFi.status() != WL_CONNECTED) return false;
    static unsigned long lastRetry = 0;
    if (millis()-lastRetry < MQTT_RETRY_MS) return false;
    lastRetry = millis();
    bool ok = mqtt.connect(MQTT_CLIENT, NULL, NULL, NULL, 0, false, NULL, true);
    if (ok) {
        mqtt.subscribe(TOPIC_STATUS,1);
        mqtt.subscribe(TOPIC_TIMESYNC,1);  // terima sinkronisasi waktu dari server
        Serial.println("[MQTT] OK");
    }
    else Serial.printf("[MQTT] Gagal rc=%d\n", mqtt.state());
    return ok;
}

bool isOnline() { return WiFi.status()==WL_CONNECTED && mqtt.connected(); }

void onMqttMessage(char* topic, byte* payload, unsigned int len) {
    // ── Handle sinkronisasi waktu dari server ─────────────────
    if (strcmp(topic, TOPIC_TIMESYNC) == 0) {
        if (!rtcAvailable) return;
        char buf[64] = {0};
        unsigned int n = min(len, (unsigned int)sizeof(buf)-1);
        memcpy(buf, payload, n);

        StaticJsonDocument<128> tdoc;
        if (deserializeJson(tdoc, buf)) {
            Serial.println("[TIMESYNC] JSON error");
            return;
        }
        long unixTime = tdoc["unix"] | 0L;
        if (unixTime <= 0) return;

     
        DateTime serverTime(unixTime);
        rtc.adjust(serverTime);
        Serial.printf("[TIMESYNC] RTC diset ke: %04d-%02d-%02d %02d:%02d:%02d\n",
            serverTime.year(), serverTime.month(), serverTime.day(),
            serverTime.hour(), serverTime.minute(), serverTime.second());
        return;
    }

    if (strcmp(topic, TOPIC_STATUS) != 0) return;
    unsigned int n = min(len,(unsigned int)sizeof(rxPayload)-1);
    memcpy(rxPayload, payload, n); rxPayload[n] = '\0';
    if (publishedAt==0 || millis()-publishedAt > WAIT_TIMEOUT_MS+1000) return;
    if (sysState != STATE_PROCESSING) return;
    portENTER_CRITICAL(&flagMux); flagRespReady = true; portEXIT_CRITICAL(&flagMux);
}

void resetScanState() {
    currentUID = ""; publishedAt = 0;
    portENTER_CRITICAL(&flagMux); flagRespReady = false; portEXIT_CRITICAL(&flagMux);
}

void prosesRespons() {
    portENTER_CRITICAL(&flagMux); flagRespReady = false; portEXIT_CRITICAL(&flagMux);
    StaticJsonDocument<512> doc;

    if (deserializeJson(doc, rxPayload)) {
        lcdShow("CEK BRIDGE","ERROR JSON");
        buzError();
        ledError();                                            
        resetScanState(); 
        lcdSetState(STATE_SHOW_RESULT,LCD_RESULT_MS); 
        return;
    }
    const char* status  = doc["status"] | "error";
    const char* nama    = doc["nama"]   | "";
    const char* uidResp = doc["uid"]    | "";
    if (strlen(uidResp)>0 && !currentUID.equalsIgnoreCase(uidResp)) {
        Serial.printf("[STALE] %s != %s\n", currentUID.c_str(), uidResp); return;
    }
    resetScanState();
    char r2[17]={0}; strncpy(r2,nama,16);
    if (strcmp(status,"success") == 0) {
        lcdShow("ABSEN BERHASIL", r2);
        ledSuccess();                                          
    }
    else if (strcmp(status,"duplicate") == 0) {
        lcdShow("SUDAH ABSEN", r2);
        buzError();
        ledError();                                            
    }
    else if (strcmp(status,"unknown") == 0) {
        lcdShow("TDK TERDAFTAR", "");
        buzError();
        ledError();                                            
    }
    else if (strcmp(status,"no_session") == 0) {
        lcdShow("SESI TDK AKTIF", "");
        buzError();
        ledError();                                            
    }
    lcdSetState(STATE_SHOW_RESULT,LCD_RESULT_MS);
}

void setup() {
    Serial.begin(115200); delay(300);
    Serial.println("\n=== GEREJA KRISTEN KEMAH DAUD ===");

    ledcAttach(BUZZER_PIN, 2000, 8);
    ledcWriteTone(BUZZER_PIN, 0);  

    pinMode(LED_GREEN, OUTPUT);
    pinMode(LED_RED,   OUTPUT);
    ledOff();

    Wire.begin(I2C_SDA, I2C_SCL);
    lcd.init(); lcd.backlight();
    lcdShow("BOOTING...", "GKKD");
    delay(800);
    rtcAvailable = rtc.begin();
    if (!rtcAvailable) { lcdShow("RTC ERROR","Pakai millis()"); delay(1000); }
   else {
   
    // rtc.adjust(DateTime(2026, 5, 8, 20, 28, 0)); 

    lcdShow("RTC OK", getTimestamp().c_str()); delay(800);
}

    SPI.begin(RFID_SCK, RFID_MISO, RFID_MOSI);
    delay(50);

    lcdShow("RFID...", "Init");
    rfid.PCD_Init();
    delay(200);
   
  
    spiSD.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    lcdShow("SD CARD...", "Init");
    sdAvailable = sdInit();
    lcdShow(sdAvailable?"SD OK":"SD ERROR", sdAvailable?"Siap":"Cek modul SD");
    delay(600);


    mqtt.setServer(MQTT_BROKER, MQTT_PORT);
    mqtt.setCallback(onMqttMessage);
    mqtt.setKeepAlive(30);
    mqtt.setBufferSize(768);

    // ── WIFI 
    lcdShow("WIFI...", "Menghubungkan");
    connectWiFi();
    unsigned long t = millis();
    while (WiFi.status()!=WL_CONNECTED && millis()-t<WIFI_TIMEOUT_MS) {
        delay(300); Serial.print(".");
    }
    Serial.println();

    if (WiFi.status()==WL_CONNECTED) {
        lcdShow("WIFI OK", WiFi.localIP().toString().c_str()); delay(600);
        connectMQTT(); delay(400);
        if (mqtt.connected() && sdHasPendingSync()) sdSyncToMQTT();
    } else {
        lcdShow("OFFLINE MODE","Siap scan"); delay(800);
    }

    // buzSuccess();
    lcdSetState(isOnline() ? STATE_STANDBY : STATE_OFFLINE_STANDBY);

    Serial.println("[BOOT] Selesai!");
    Serial.println("[PIN] RFID VSPI: SCK=18 MISO=19 MOSI=23 SS=5 RST=4");
    Serial.println("[PIN] SD   HSPI: SCK=14 MISO=13 MOSI=27 CS=15");
    Serial.println("[PIN] LED : GREEN=32 RED=25");                     
}


void loop() {
    buzTick();
    ledTick();                                                 

    if (WiFi.status()!=WL_CONNECTED) connectWiFi();
    else if (!mqtt.connected()) connectMQTT();
    if (isOnline()) mqtt.loop();

    bool online = isOnline();

    if (!online) {
        wasOffline = true;
        if (sysState==STATE_STANDBY)    lcdSetState(STATE_OFFLINE_STANDBY);
        if (sysState==STATE_PROCESSING) { resetScanState(); lcdSetState(STATE_OFFLINE_STANDBY); }
    } else if (wasOffline) {
        wasOffline = false; lastSyncCheck = 0;
        if (sysState==STATE_OFFLINE_STANDBY) lcdSetState(STATE_STANDBY);
        Serial.println("[CONN] Online kembali");
    }

    if (stateTimer>0 && millis()>=stateTimer) {
        stateTimer = 0;
        if (sysState==STATE_SHOW_RESULT || sysState==STATE_OFFLINE_SAVED)
            lcdSetState(online ? STATE_STANDBY : STATE_OFFLINE_STANDBY);
    }

    if (online && !isSyncing && sdAvailable &&
        millis()-lastSyncCheck>=SYNC_INTERVAL_MS &&
        sysState==STATE_STANDBY && sdHasPendingSync()) {
        
        lastSyncCheck = millis();
        sdSyncToMQTT();
        lcdSetState(STATE_STANDBY);
    }

    {
        portENTER_CRITICAL(&flagMux);
        bool ready = flagRespReady;
        portEXIT_CRITICAL(&flagMux);
        if (ready) { prosesRespons(); return; }
    }

    if (sysState==STATE_PROCESSING &&
     millis()-waitStart>WAIT_TIMEOUT_MS) {

        lcdShow("TIMEOUT","CEK BRIDGE");
        buzError(); 
        ledError();  

        resetScanState();
        lcdSetState(STATE_SHOW_RESULT,LCD_RESULT_MS); 
        return;
    }

    if (sysState!=STATE_STANDBY && sysState!=STATE_OFFLINE_STANDBY) return;
    
    if (!rfid.PICC_IsNewCardPresent()) return;
    if (!rfid.PICC_ReadCardSerial())   return;

    String uid = "";
    for (byte i=0; i<rfid.uid.size; i++) {
        if (rfid.uid.uidByte[i]<0x10) uid += "0";
        uid += String(rfid.uid.uidByte[i], HEX);
    }
    uid.toUpperCase();
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();

    Serial.printf("[SCAN] UID: %s\n", uid.c_str());

    unsigned long nowMs = millis();
    if (uid==lastUID && nowMs-lastScanTime<DEBOUNCE_MS) { 
        Serial.println("[DEBOUNCE] Skip");
         return;
          }
    lastUID = uid; 
    lastScanTime = nowMs; 
    currentUID = uid;
    String ts = getTimestamp();
    buzScan();

    if (!online) {
        sdSaveOffline(uid, ts);
         ledSuccess();
        lcdSetState(STATE_OFFLINE_SAVED, LCD_RESULT_MS);
        return;
    }

    lcdSetState(STATE_PROCESSING);
    portENTER_CRITICAL(&flagMux); flagRespReady = false; portEXIT_CRITICAL(&flagMux);

    StaticJsonDocument<192> tx;
    tx["uid"] = uid; tx["timestamp"] = ts;
    char buf[192]; serializeJson(tx, buf);

    waitStart = publishedAt = millis();
    bool ok = mqtt.publish(
        TOPIC_SCAN,
        (uint8_t*)buf,
        strlen(buf),
        false
        );

    Serial.printf("[PUB] %s → %s\n", buf, ok?"OK":"GAGAL");

    if (!ok) {
        lcdShow("MQTT ERROR","COBA LAGI");
        buzError(); ledError();                               
        resetScanState();
        lcdSetState(STATE_SHOW_RESULT,LCD_RESULT_MS);
    }
}