/*************************************************************
  ESP32 nhan du lieu tu Arduino Nano qua UART + radar HLK-LD2410B
  + dieu khien rao bang 2 SERVO, day du lieu len ERa

  Ket noi Nano (UART2):
    Nano D3 (TX) -> ESP32 GPIO34 (RX)   (can chia ap 5V -> 3.3V)
    Nano D2 (RX) <- ESP32 GPIO25 (TX)
    GND chung

  Ket noi HLK-LD2410B (UART1, 256000 baud):
    HLK TX -> ESP32 GPIO16 (RX)
    HLK RX <- ESP32 GPIO17 (TX)

  Ket noi SERVO rao (dung ledcWrite co san cua ESP32, KHONG can thu vien):
    Servo 1 tin hieu <- ESP32 GPIO18
    Servo 2 tin hieu <- ESP32 GPIO19
    Nguon servo: 5V RIENG (khong lay tu chan 3.3V/5V cua ESP32), GND noi chung voi ESP32
    MO   : servo 1 (GPIO18) = 0,   servo 2 (GPIO19) = 180
    DONG : servo 1 (GPIO18) = 180, servo 2 (GPIO19) = 0
    Servo quay tu tu tung do mot (chinh toc do o SERVO_BUOC_MS)


  Nut nhan vat ly (noi giua chan va GND, dung dien tro keo len ben trong):
    Nut 1 (DONG rao) -> ESP32 GPIO4    (giong nut V4 tren app)
    Nut 2 (MO rao)   -> ESP32 GPIO23   (giong nut V5 tren app)

  ESP-NOW voi mach phu (truyen canh bao chay 2 chieu):
    MAC mach chinh: 8C:4F:00:D0:BF:C4
    MAC mach phu  : 8C:4F:00:CF:86:A8

  Chuoi nhan tu Nano:
    KC,Gio,Khoi,Mua,Lua
    VD: 25.4,120,98,1010,1015

  Dieu khien rao (servo quay tu tu den goc dich roi dung):
    - Nut 1 (V4 = 1) -> DONG rao (ve 180 do), im lang, khong SMS
    - Nut 2 (V5 = 1) -> MO rao  (ve 0 do), im lang, khong SMS
    - Tu dong MO (thoat hiem) khi co LUA, KHOI vuot nguong
      hoac mach phu bao chay qua ESP-NOW.
      Uu tien cao nhat: bo qua mua/gio/nguoi, khoa nut dong.
    - Tu dong DONG khi khong chay va CHI CAN 1 trong cac dieu kien:
        + Co nguoi (radar) VA sieu am < 10 cm
        + Co mua
        + Gio > 10 m/s

  Cau hinh ERa (Virtual Pin):
    DIS          -> V0  (cm)
    Smoke        -> V1  (ppm)
    Rain         -> V2  (%)
    Fire         -> V3  (%)
    Nut 1 (dong) -> V4  (app gui 1/0)
    Nut 2 (mo)   -> V5  (app gui 1/0)
    Wind         -> V6  (m/s)
    Radar KC     -> V7  (cm, 0 = khong co nguoi)
    Co nguoi     -> V8  (chuoi "CO NGUOI" / "KHONG CO NGUOI")
    Trang thai rao -> V9 (chuoi "RAO DANG MO" / "RAO DA DONG" / "DANG DONG..." / "DANG MO...")
    Mach phu     -> V10 (chuoi "BINH THUONG" / "CHAY" / "MAT KET NOI")

  Ma canh bao gui xuong Nano (moi 500ms, dang "CB:x"):
    0 = Binh thuong
    1 = Gio > 10 m/s
    2 = Co mua
    3 = Co nguoi + sieu am < 10 cm
    4 = Co lua
    5 = Khoi vuot nguong
    8 = Nguy hiem tu xa (mach phu bao chay hoac bam nut bao dong)
    (Nhieu canh bao cung luc -> gui ma uu tien cao nhat:
     Nguy hiem tu xa (mach phu) > Lua > Khoi > Gio > Mua > Nguoi)
 *************************************************************/

// Enable debug console
#define ERA_DEBUG

/* Define MQTT host */
#define DEFAULT_MQTT_HOST "mqtt1.eoh.io"

// You should get Auth Token in the ERa App or ERa Dashboard
#define ERA_AUTH_TOKEN "YOUR_ERA_AUTH_TOKEN"

/* Define setting button */
// #define BUTTON_PIN              0

#if defined(BUTTON_PIN)
    // Active low (false), Active high (true)
    #define BUTTON_INVERT       false
    #define BUTTON_HOLD_TIMEOUT 5000UL

    // This directive is used to specify whether the configuration should be erased.
    // If it's set to true, the configuration will be erased.
    #define ERA_ERASE_CONFIG    false
#endif

#include <Arduino.h>
#include <ERa.hpp>
#include <ld2410.h>
#include <WiFi.h>
#include <esp_now.h>

const char ssid[] = "YOUR_WIFI_SSID";
const char pass[] = "YOUR_WIFI_PASSWORD";

WiFiClient mbTcpClient;

// ===== UART VOI NANO =====
#define NANO_RX   34
#define NANO_TX   25
#define NANO_BAUD 9600

HardwareSerial nanoSerial(2);

char    bufNano[64];
uint8_t idxNano = 0;

// ===== UART HLK-LD2410B =====
#define RADAR_SERIAL  Serial1
#define RADAR_RX_PIN  16
#define RADAR_TX_PIN  17
#define RADAR_BAUD    256000

ld2410 radar;

#define MIN_DISTANCE 30
#define MAX_DISTANCE 120

int  radarKC     = 0;   // cm, 0 = khong co nguoi
int  trongVung   = 0;   // 0/1
bool radarOK     = false;
unsigned long lastRadarPrint = 0;

// =============================================================
// ===== DIEU KHIEN RAO (2 SERVO) =====
// =============================================================
#define SERVO1_PIN   18
#define SERVO2_PIN   19

#define GOC_MO       0      // Rao mo
#define GOC_DONG     180    // Rao dong

// Toc do: moi SERVO_BUOC_MS quay SERVO_BUOC_DO do
// 30ms x 1 do -> di het 180 do mat khoang 5.4 giay
// Muon cham hon: tang SERVO_BUOC_MS (vd 50). Muon nhanh hon: giam (vd 15)
#define SERVO_BUOC_MS   30UL
#define SERVO_BUOC_DO   1

// 1 = servo 2 quay nguoc chieu servo 1 (2 canh rao lap doi xung)
// 0 = 2 servo quay cung goc
#define SERVO2_DAO_CHIEU   1

#define KC_SIEU_AM_NGUONG   10.0f   // cm
#define GIO_NGUONG_MS       10.0f   // m/s

// ===== PWM SERVO BANG LEDC (giong code test servo) =====
#define SERVO_TAN_SO       50      // 50Hz -> chu ky 20ms
#define SERVO_DO_PHAN_GIAI 16      // 16 bit: 0 - 65535
#define SERVO_DUTY_MIN     1638    // Duty o 0 do   (~0.5ms)
#define SERVO_DUTY_MAX     8192    // Duty o 180 do (~2.5ms)
#define SERVO1_KENH        2       // Kenh 2 va 3 dung chung timer (core ESP32 2.x)
#define SERVO2_KENH        3

int gocHienTai = GOC_MO;
int gocDich    = GOC_MO;
unsigned long tServo = 0;

enum TrangThaiRao {
    RAO_MO        = 0,
    RAO_DONG      = 1,
    RAO_DANG_DONG = 2,
    RAO_DANG_MO   = 3
};

TrangThaiRao trangThaiRao = RAO_MO;   // Luc khoi dong dua rao ve vi tri mo (0 do)

bool lenhDong = false;   // Co tu nut 1
bool lenhMo   = false;   // Co tu nut 2
const char *lyDoDong = "";

unsigned long tDungDongCo = 0;   // Luc servo vua dung

// =============================================================
// ===== ESP-NOW VOI MACH PHU =====
// =============================================================
uint8_t macPhu[] = {0x8C, 0x4F, 0x00, 0xCF, 0x86, 0xA8};

// Goi tin dung chung cho ca 2 mach
typedef struct __attribute__((packed)) {
    uint8_t  chay;         // 1 = mach GUI dang phat hien chay tai cho no
    uint8_t  nguyenNhan;   // Bit 0: lua, bit 1: MQ2/khoi, bit 2: MQ135
    uint16_t lua;
    uint16_t mq2;
    uint16_t mq135;
} GoiTin;

#define CHU_KY_GUI_PHU   500UL
#define TIMEOUT_PHU      3000UL   // Mat goi tin qua 3s -> coi nhu mach phu khong chay

bool espNowOK = false;
unsigned long tThuEspNow = 0;
unsigned long tGuiPhu    = 0;

volatile bool          chayPhuNhan = false;
volatile bool          daNhanPhu   = false;
volatile unsigned long tNhanPhu    = 0;

bool chayPhu   = false;   // Mach phu dang bao chay (da qua kiem tra timeout)
bool phuKetNoi = false;

// =============================================================
// ===== THONG SO CHUYEN DOI =====
// =============================================================
#define ADC_MAX   1023.0f
#define ADC_VREF  5.0f

#define GIO_V_MIN   0.0f
#define GIO_V_MAX   5.0f
#define GIO_MAX_MS  30.0f

#define KHOI_V_SACH     0.40f
#define KHOI_V_MAX      4.50f
#define KHOI_PPM_MIN    10.0f
#define KHOI_PPM_MAX    1000.0f
#define KHOI_NGUONG_PPM 300.0f

#define MUA_ADC_KHO   1023.0f
#define MUA_ADC_UOT   300.0f

#define LUA_ADC_KHONG   1023.0f
#define LUA_ADC_MAX     100.0f
#define LUA_NGUONG_PCT  40.0f

// ===== DU LIEU THO TU NANO =====
float kc      = -1;
int   rawGio  = 0;
int   rawKhoi = 0;
int   rawMua  = 0;
int   rawLua  = 0;

// ===== DU LIEU DA CHUYEN DOI =====
float gioMS     = 0;
float khoiPPM   = 0;
float muaPct    = 0;
float luaPct    = 0;
int   mucMua    = 0;
int   coLua     = 0;
int   coKhoi    = 0;

bool coDuLieu = false;

// ===== MA CANH BAO GUI XUONG NANO =====
#define CB_BINH_THUONG  0
#define CB_GIO          1
#define CB_MUA          2
#define CB_NGUOI        3
#define CB_LUA          4
#define CB_KHOI         5
#define CB_CHAY_PHU     8

#define CHU_KY_GUI_NANO 500UL
unsigned long tGuiNano = 0;

#if defined(ERA_AUTOMATION)
    #include <Automation/ERaSmart.hpp>

    #if defined(ESP32) || defined(ESP8266)
        #include <Time/ERaEspTime.hpp>
        ERaEspTime syncTime;
    #else
        #define USE_BASE_TIME

        #include <Time/ERaBaseTime.hpp>
        ERaBaseTime syncTime;
    #endif

    ERaSmart smart(ERa, syncTime);
#endif

#if defined(BUTTON_PIN)
    #include <ERa/ERaButton.hpp>

    ERaButton button;

    #if ERA_VERSION_NUMBER >= ERA_VERSION_VAL(1, 6, 0)
        static void eventButton(uint16_t pin, ButtonEventT event) {
            if (event != ButtonEventT::BUTTON_ON_HOLD) {
                return;
            }
            ERa.switchToConfig(ERA_ERASE_CONFIG);
            (void)pin;
        }
    #elif ERA_VERSION_NUMBER >= ERA_VERSION_VAL(1, 2, 0)
        static void eventButton(uint8_t pin, ButtonEventT event) {
            if (event != ButtonEventT::BUTTON_ON_HOLD) {
                return;
            }
            ERa.switchToConfig(ERA_ERASE_CONFIG);
            (void)pin;
        }
    #else
        static void eventButton(ButtonEventT event) {
            if (event != ButtonEventT::BUTTON_ON_HOLD) {
                return;
            }
            ERa.switchToConfig(ERA_ERASE_CONFIG);
        }
    #endif

    #if defined(ESP32)
        #include <pthread.h>

        pthread_t pthreadButton;

        static void* handlerButton(void* args) {
            for (;;) {
                button.run();
                ERaDelay(10);
            }
            pthread_exit(NULL);
        }

        void initButton() {
            pinMode(BUTTON_PIN, INPUT);
            button.setButton(BUTTON_PIN, digitalRead, eventButton,
                            BUTTON_INVERT).onHold(BUTTON_HOLD_TIMEOUT);
            pthread_create(&pthreadButton, NULL, handlerButton, NULL);
        }
    #endif
#endif

// =============================================================
// ===== HAM CHUYEN DOI =====
// =============================================================
float mapClamp(float x, float inMin, float inMax, float outMin, float outMax)
{
    float y = (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
    float lo = min(outMin, outMax);
    float hi = max(outMin, outMax);
    if (y < lo) y = lo;
    if (y > hi) y = hi;
    return y;
}

float adcToVolt(int raw)
{
    return raw * ADC_VREF / ADC_MAX;
}

float doiGio(int raw)
{
    return mapClamp(adcToVolt(raw), GIO_V_MIN, GIO_V_MAX, 0.0f, GIO_MAX_MS);
}

float doiKhoi(int raw)
{
    return mapClamp(adcToVolt(raw), KHOI_V_SACH, KHOI_V_MAX, KHOI_PPM_MIN, KHOI_PPM_MAX);
}

float doiMua(int raw)
{
    return mapClamp(raw, MUA_ADC_KHO, MUA_ADC_UOT, 0.0f, 100.0f);
}

int phanLoaiMua(float pct)
{
    if (pct < 10) return 0;   // Khong mua
    if (pct < 40) return 1;   // Mua nho
    if (pct < 70) return 2;   // Mua vua
    return 3;                 // Mua to
}

float doiLua(int raw)
{
    return mapClamp(raw, LUA_ADC_KHONG, LUA_ADC_MAX, 0.0f, 100.0f);
}

void chuyenDoi()
{
    gioMS   = doiGio(rawGio);
    khoiPPM = doiKhoi(rawKhoi);
    muaPct  = doiMua(rawMua);
    luaPct  = doiLua(rawLua);

    mucMua  = phanLoaiMua(muaPct);
    coLua   = (luaPct  >= LUA_NGUONG_PCT)  ? 1 : 0;
    coKhoi  = (khoiPPM >= KHOI_NGUONG_PPM) ? 1 : 0;
}

// ===== TACH CHUOI TU NANO =====
void tachChuoi(const char *s)
{
    float a;
    int b, c, d, e;

    if (sscanf(s, "%f,%d,%d,%d,%d", &a, &b, &c, &d, &e) == 5)
    {
        kc      = a;
        rawGio  = b;
        rawKhoi = c;
        rawMua  = d;
        rawLua  = e;

        chuyenDoi();
        coDuLieu = true;

        Serial.printf("Tho : KC=%.1f Gio=%d Khoi=%d Mua=%d Lua=%d\n",
                      kc, rawGio, rawKhoi, rawMua, rawLua);
        Serial.printf("Doi : Gio=%.1f m/s | Khoi=%.0f ppm | Mua=%.0f%% (muc %d) | Lua=%.0f%%\n",
                      gioMS, khoiPPM, muaPct, mucMua, luaPct);
    }
    else
    {
        Serial.print("Chuoi loi: ");
        Serial.println(s);
    }
}

// ===== DOC UART NANO KHONG CHAN =====
void docNano()
{
    while (nanoSerial.available())
    {
        char ch = nanoSerial.read();

        if (ch == '\r')
            continue;

        if (ch == '\n')
        {
            bufNano[idxNano] = '\0';
            if (idxNano > 0)
                tachChuoi(bufNano);
            idxNano = 0;
        }
        else if (idxNano < sizeof(bufNano) - 1)
        {
            bufNano[idxNano++] = ch;
        }
        else
        {
            idxNano = 0;
        }
    }
}

// =============================================================
// ===== RADAR HLK-LD2410B =====
// =============================================================
void khoiDongRadar()
{
    RADAR_SERIAL.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    delay(500);

    if (radar.begin(RADAR_SERIAL))
    {
        radarOK = true;
        Serial.print("HLK CONNECT OK - Firmware: ");
        Serial.print(radar.firmware_major_version);
        Serial.print(".");
        Serial.print(radar.firmware_minor_version);
        Serial.print(".");
        Serial.println(radar.firmware_bugfix_version, HEX);
    }
    else
    {
        radarOK = false;
        Serial.println("HLK CONNECT FAIL");
    }
}

void docRadar()
{
    radar.read();

    if (!radar.isConnected())
    {
        radarKC   = 0;
        trongVung = 0;
        return;
    }

    if (radar.presenceDetected())
    {
        int d = 0;
        if (radar.stationaryTargetDetected())
            d = radar.stationaryTargetDistance();
        else if (radar.movingTargetDetected())
            d = radar.movingTargetDistance();

        radarKC   = d;
        trongVung = (d >= MIN_DISTANCE && d <= MAX_DISTANCE) ? 1 : 0;
    }
    else
    {
        radarKC   = 0;
        trongVung = 0;
    }

    if (millis() - lastRadarPrint >= 1000)
    {
        lastRadarPrint = millis();
        if (radarKC > 0)
            Serial.printf("Radar: %d cm -> %s\n", radarKC,
                          trongVung ? ">>> NGUOI TRONG VUNG 30-120cm <<<"
                                    : "Ngoai vung cho phep");
        else
            Serial.println("Radar: Khong co nguoi");
    }
}

// =============================================================
// ===== SERVO RAO =====
// =============================================================
// Doi goc (0-180) sang gia tri duty cua ledcWrite (giong code test servo)
uint32_t gocSangDuty(int goc)
{
    goc = constrain(goc, 0, 180);
    return map(goc, 0, 180, SERVO_DUTY_MIN, SERVO_DUTY_MAX);
}

// Ghi cung 1 goc ra ca 2 servo
void ghiServo(int goc)
{
    int goc2 = SERVO2_DAO_CHIEU ? (180 - goc) : goc;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    // Core 3.x: ledcWrite theo CHAN
    ledcWrite(SERVO1_PIN, gocSangDuty(goc));
    ledcWrite(SERVO2_PIN, gocSangDuty(goc2));
#else
    // Core 2.x: ledcWrite theo KENH
    ledcWrite(SERVO1_KENH, gocSangDuty(goc));
    ledcWrite(SERVO2_KENH, gocSangDuty(goc2));
#endif
}

void khoiDongServo()
{
    // PWM Servo: 50Hz - 16 bit
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    // Core 3.x: gan thang vao chan, khong con ledcSetup/ledcAttachPin
    ledcAttach(SERVO1_PIN, SERVO_TAN_SO, SERVO_DO_PHAN_GIAI);
    ledcAttach(SERVO2_PIN, SERVO_TAN_SO, SERVO_DO_PHAN_GIAI);
#else
    ledcSetup(SERVO1_KENH, SERVO_TAN_SO, SERVO_DO_PHAN_GIAI);
    ledcSetup(SERVO2_KENH, SERVO_TAN_SO, SERVO_DO_PHAN_GIAI);
    ledcAttachPin(SERVO1_PIN, SERVO1_KENH);
    ledcAttachPin(SERVO2_PIN, SERVO2_KENH);
#endif

    gocHienTai = GOC_MO;
    gocDich    = GOC_MO;
    ghiServo(gocHienTai);
}

const char* chuoiTrangThaiRao()
{
    switch (trangThaiRao) {
        case RAO_MO:        return "RAO DANG MO";
        case RAO_DONG:      return "RAO DA DONG";
        case RAO_DANG_DONG: return "DANG DONG...";
        case RAO_DANG_MO:   return "DANG MO...";
    }
    return "";
}

void guiTrangThaiRao()
{
    ERa.virtualWrite(V9, chuoiTrangThaiRao());
}

// Quay servo tu tu ve goc dich, khong chan loop
void xuLyServo()
{
    if (trangThaiRao != RAO_DANG_DONG && trangThaiRao != RAO_DANG_MO)
        return;
    if (millis() - tServo < SERVO_BUOC_MS)
        return;
    tServo = millis();

    if (gocHienTai < gocDich) {
        gocHienTai += SERVO_BUOC_DO;
        if (gocHienTai > gocDich) gocHienTai = gocDich;
    }
    else if (gocHienTai > gocDich) {
        gocHienTai -= SERVO_BUOC_DO;
        if (gocHienTai < gocDich) gocHienTai = gocDich;
    }

    ghiServo(gocHienTai);

    // Da toi goc dich -> xong
    if (gocHienTai == gocDich)
    {
        tDungDongCo  = millis();
        trangThaiRao = (trangThaiRao == RAO_DANG_DONG) ? RAO_DONG : RAO_MO;
        Serial.println(trangThaiRao == RAO_DONG ? ">>> RAO DA DONG" : ">>> RAO DA MO");
        guiTrangThaiRao();
    }
}

// Co lua hoac khoi vuot nguong -> phai mo rao thoat hiem
bool chayTaiCho()
{
    return coDuLieu && (coLua || coKhoi);
}

// Chay tai mach chinh HOAC mach phu bao chay
bool coChay()
{
    return chayTaiCho() || chayPhu;
}

const char* lyDoChay()
{
    if (coDuLieu && coLua)  return "Co lua";
    if (coDuLieu && coKhoi) return "Khoi vuot nguong";
    return "Mach phu bao chay";
}

// =============================================================
// ===== ESP-NOW =====
// =============================================================
void xuLyGoiNhan(const uint8_t *mac, const uint8_t *data, int len)
{
    // Chi nhan tu mach phu
    if (memcmp(mac, macPhu, 6) != 0)
        return;
    if (len < 1)
        return;

    chayPhuNhan = (data[0] == 1);   // Byte dau la co "chay"
    daNhanPhu   = true;
    tNhanPhu    = millis();
}

// Core ESP32 Arduino 3.x doi kieu ham callback
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onNhanEspNow(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    xuLyGoiNhan(info->src_addr, data, len);
}
#else
void onNhanEspNow(const uint8_t *mac, const uint8_t *data, int len)
{
    xuLyGoiNhan(mac, data, len);
}
#endif

// Goi lien tuc trong loop
void xuLyEspNow()
{
    // Cho WiFi ket noi xong moi khoi dong ESP-NOW (de dung kenh cua router)
    if (!espNowOK)
    {
        if (WiFi.status() != WL_CONNECTED)
            return;
        if (millis() - tThuEspNow < 2000)
            return;
        tThuEspNow = millis();

        if (esp_now_init() != ESP_OK) {
            Serial.println("ESP-NOW INIT LOI");
            return;
        }

        esp_now_register_recv_cb(onNhanEspNow);

        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, macPhu, 6);
        peer.channel = 0;              // 0 = dung kenh WiFi hien tai
        peer.ifidx   = WIFI_IF_STA;
        peer.encrypt = false;

        if (!esp_now_is_peer_exist(macPhu) && esp_now_add_peer(&peer) != ESP_OK) {
            Serial.println("ESP-NOW THEM PEER LOI");
            esp_now_deinit();
            return;
        }

        espNowOK = true;
        Serial.printf("ESP-NOW OK - kenh %d - MAC %s\n",
                      WiFi.channel(), WiFi.macAddress().c_str());
        return;
    }

    // Trang thai mach phu (co kiem tra timeout)
    phuKetNoi = daNhanPhu && (millis() - tNhanPhu <= TIMEOUT_PHU);

    bool moi = phuKetNoi && chayPhuNhan;
    if (moi != chayPhu)
        Serial.println(moi ? ">>> MACH PHU BAO CHAY" : ">>> MACH PHU HET CHAY");
    chayPhu = moi;

    // Gui trang thai chay CUA CHINH MACH CHINH sang mach phu
    if (millis() - tGuiPhu >= CHU_KY_GUI_PHU)
    {
        tGuiPhu = millis();

        GoiTin g = {};
        g.chay = chayTaiCho() ? 1 : 0;
        if (coDuLieu && coLua)  g.nguyenNhan |= 0x01;
        if (coDuLieu && coKhoi) g.nguyenNhan |= 0x02;

        esp_now_send(macPhu, (uint8_t *)&g, sizeof(g));
    }
}

// Tra ve true neu CHI CAN 1 trong cac dieu kien thoa man
bool canDongRao()
{
    // Co nguoi VA sieu am < 10 cm (phai du ca 2)
    if (trongVung == 1 && coDuLieu && kc > 0 && kc < KC_SIEU_AM_NGUONG) {
        lyDoDong = "Co nguoi + sieu am < 10cm";
        return true;
    }
    if (coDuLieu && mucMua >= 1) {
        lyDoDong = "Co mua";
        return true;
    }
    if (coDuLieu && gioMS > GIO_NGUONG_MS) {
        lyDoDong = "Gio > 10 m/s";
        return true;
    }
    return false;
}

void batDauDong(const char *lyDo)
{
    if (trangThaiRao == RAO_DONG || trangThaiRao == RAO_DANG_DONG)
        return;

    // Dang mo do chung ma phai dong -> servo tu dao chieu tu goc hien tai
    gocDich      = GOC_DONG;
    trangThaiRao = RAO_DANG_DONG;
    Serial.printf(">>> DONG RAO - Ly do: %s\n", lyDo);
    guiTrangThaiRao();
}

// khanCap = true  : mo thoat hiem (chay), bo qua mua/gio/nguoi
// khanCap = false : mo thu cong, bi chan khi dang co dieu kien phai dong
void batDauMo(bool khanCap, const char *lyDo)
{
    if (trangThaiRao == RAO_MO || trangThaiRao == RAO_DANG_MO)
        return;

    if (!khanCap && canDongRao()) {
        Serial.printf(">>> KHONG MO RAO - dang co: %s\n", lyDoDong);
        return;
    }

    // Dang dong do chung ma phai mo -> servo tu dao chieu tu goc hien tai
    gocDich      = GOC_MO;
    trangThaiRao = RAO_DANG_MO;
    Serial.printf(">>> MO RAO - Ly do: %s\n", lyDo);
    guiTrangThaiRao();
}

// =============================================================
// ===== CANH BAO GUI XUONG NANO =====
// =============================================================
int tinhMaCanhBao()
{
    // Mach phu bao nguy hiem -> LUON uu tien gui "nguy hiem tu xa"
    if (chayPhu)                                 return CB_CHAY_PHU;
    if (coDuLieu && coLua)                       return CB_LUA;
    if (coDuLieu && coKhoi)                      return CB_KHOI;
    if (coDuLieu && gioMS > GIO_NGUONG_MS)       return CB_GIO;
    if (coDuLieu && mucMua >= 1)                 return CB_MUA;
    if (coDuLieu && trongVung == 1 && kc > 0 && kc < KC_SIEU_AM_NGUONG)
                                                 return CB_NGUOI;
    return CB_BINH_THUONG;
}

void guiCanhBaoNano()
{
    if (millis() - tGuiNano < CHU_KY_GUI_NANO)
        return;
    tGuiNano = millis();

    int ma = tinhMaCanhBao();
    nanoSerial.printf("CB:%d\n", ma);
}

// =============================================================
// ===== NUT NHAN VAT LY =====
// =============================================================
#define NUT1_PIN          4      // DONG rao (im lang), giong V4
#define NUT2_PIN          23     // MO rao (im lang), giong V5
#define NUT_NHAN          LOW    // Nhan = noi GND
#define NUT_CHONG_DOI_MS  50UL

bool nut1OnDinh = !NUT_NHAN, nut1Cuoi = !NUT_NHAN;
bool nut2OnDinh = !NUT_NHAN, nut2Cuoi = !NUT_NHAN;
unsigned long tNut1Doi = 0, tNut2Doi = 0;

// Tra ve true dung 1 lan moi khi nut vua duoc nhan (da chong doi)
bool nutVuaNhan(uint8_t pin, bool &onDinh, bool &cuoi, unsigned long &tDoi)
{
    bool doc = digitalRead(pin);

    if (doc != cuoi) {
        cuoi = doc;
        tDoi = millis();
    }

    if (millis() - tDoi >= NUT_CHONG_DOI_MS && doc != onDinh) {
        onDinh = doc;
        if (onDinh == NUT_NHAN)
            return true;
    }
    return false;
}

void docNutNhan()
{
    if (nutVuaNhan(NUT1_PIN, nut1OnDinh, nut1Cuoi, tNut1Doi)) {
        Serial.println("Nut nhan 1 (GPIO4): DONG rao");
        lenhDong = true;
    }
    if (nutVuaNhan(NUT2_PIN, nut2OnDinh, nut2Cuoi, tNut2Doi)) {
        Serial.println("Nut nhan 2 (GPIO23): MO rao");
        lenhMo = true;
    }
}

// Goi lien tuc trong loop
void xuLyRao()
{
    bool chay = coChay();

    // Lenh tu app
    // Nut 1: DONG rao thu cong, im lang
    if (lenhDong) {
        lenhDong = false;
        if (!chay) {                   // Dang chay thi khong cho dong
            batDauDong("Nut 1");
        }
        else
            Serial.println(">>> KHONG DONG RAO - dang co chay");
    }
    // Nut 2: MO rao thu cong, im lang (khong coi, khong SMS)
    if (lenhMo) {
        lenhMo = false;
        batDauMo(false, "Nut 2");
    }

    // Chay uu tien cao nhat -> mo rao thoat hiem
    if (chay)
        batDauMo(true, lyDoChay());
    // Khong chay -> tu dong dong khi co 1 trong cac dieu kien
    else if (canDongRao())
        batDauDong(lyDoDong);

    // Quay servo tu tu ve goc dich
    xuLyServo();
}

// ===== NHAN LENH TU APP ERa =====
ERA_WRITE(V4) {          // Nut 1: DONG rao (im lang)
    if (param.getInt() == 1)
        lenhDong = true;
}

ERA_WRITE(V5) {          // Nut 2: MO rao (im lang)
    if (param.getInt() == 1)
        lenhMo = true;
}

/* This function will run every time ERa is connected */
ERA_CONNECTED() {
    ERA_LOG(ERA_PSTR("ERa"), ERA_PSTR("ERa connected!"));
    guiTrangThaiRao();
}

/* This function will run every time ERa is disconnected */
ERA_DISCONNECTED() {
    ERA_LOG(ERA_PSTR("ERa"), ERA_PSTR("ERa disconnected!"));
}

/* Gui du lieu len ERa moi giay */
void timerEvent() {
    ERa.virtualWrite(V7, radarKC);

    if (trongVung == 1) {
        ERa.virtualWrite(V8, "CO NGUOI");
    }
    else {
        ERa.virtualWrite(V8, "KHONG CO NGUOI");
    }

    ERa.virtualWrite(V9, chuoiTrangThaiRao());

    if (!phuKetNoi)
        ERa.virtualWrite(V10, "MAT KET NOI");
    else
        ERa.virtualWrite(V10, chayPhu ? "CHAY" : "BINH THUONG");

    if (!coDuLieu)
        return;

    ERa.virtualWrite(V0, (int)lroundf(kc));        // DIS (cm)
    ERa.virtualWrite(V1, (int)lroundf(khoiPPM));   // Smoke (ppm)
    ERa.virtualWrite(V2, (int)lroundf(muaPct));    // Rain (%)
    ERa.virtualWrite(V3, (int)lroundf(luaPct));    // Fire (%)
    ERa.virtualWrite(V6, (int)lroundf(gioMS));     // Wind (m/s)
}

#if defined(USE_BASE_TIME)
    unsigned long getTimeCallback() {
        return 0;
    }
#endif

void setup() {
#if defined(ERA_DEBUG)
    Serial.begin(115200);
#endif

    /* Servo rao: dua ve vi tri mo (0 do) luc khoi dong */
    khoiDongServo();

    /* Nut nhan vat ly */
    pinMode(NUT1_PIN, INPUT_PULLUP);
    pinMode(NUT2_PIN, INPUT_PULLUP);

    /* UART voi Nano */
    nanoSerial.begin(NANO_BAUD, SERIAL_8N1, NANO_RX, NANO_TX);

    /* UART voi HLK-LD2410B */
    khoiDongRadar();

#if defined(BUTTON_PIN)
    initButton();
    ERa.setPersistent(true);
#endif

#if defined(USE_BASE_TIME)
    syncTime.setGetTimeCallback(getTimeCallback);
#endif

    ERa.setModbusClient(mbTcpClient);
    ERa.setScanWiFi(true);
    ERa.begin(ssid, pass);

    ERa.addInterval(1000L, timerEvent);
}

void loop() {
    ERa.run();
    docNano();
    docRadar();
    xuLyEspNow();
    docNutNhan();
    xuLyRao();
    guiCanhBaoNano();
}