/*************************************************************
  MACH PHU (ESP32): doc cam bien lua + MQ2 + MQ135 + nut bao chay,
  dieu khien relay coi, truyen canh bao chay hai chieu voi mach chinh
  qua ESP-NOW.

  MAC mach chinh: 8C:4F:00:D0:BF:C4
  MAC mach phu  : 8C:4F:00:D0:61:9C

  Ket noi (dung chan ADC1 vi ADC2 khong doc duoc khi bat WiFi/ESP-NOW):
    Cam bien lua AO -> GPIO34
    MQ2   AO        -> GPIO35
    MQ135 AO        -> GPIO32
    Relay coi IN    -> GPIO26
    Nut bao chay    -> GPIO25 (noi giua GPIO25 va GND, dung dien tro keo len ben trong)

  LUU Y: module MQ cap 5V thi chan AO co the len toi 5V
         -> phai chia ap xuong 3.3V truoc khi vao ESP32.

  Hoat dong:
    - Moi 200ms doc 3 cam bien, tu so sanh nguong
    - Nut bao chay: bam 1 lan -> BAT canh bao, bam lan nua -> TAT
      (doi NUT_KIEU_GIU thanh 1 neu muon chi bao khi dang giu nut)
    - chayTaiCho = cam bien vuot nguong HOAC nut dang bat
    - Moi 500ms gui goi tin (trang thai chay + gia tri cam bien) sang mach chinh
    - Nhan goi tin tu mach chinh -> chayTuXa
    - Relay coi BAT khi chayTaiCho HOAC chayTuXa
    - Qua 3 giay khong nhan duoc goi nao -> coi nhu mach chinh khong chay
    - Tu do kenh WiFi cua router de trung kenh voi mach chinh
 *************************************************************/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ===== WIFI CUA ROUTER MA MACH CHINH DANG KET NOI =====
// Chi dung de do kenh, mach phu KHONG ket noi vao router
const char WIFI_SSID[] = "YOUR_WIFI_SSID";
#define KENH_MAC_DINH   1

// ===== MAC MACH CHINH =====
uint8_t macChinh[] = {0x8C, 0x4F, 0x00, 0xD0, 0xBF, 0xC4};

// ===== CHAN =====
#define LUA_PIN     34
#define MQ2_PIN     35
#define MQ135_PIN   32
#define RELAY_PIN   26
#define NUT_PIN     25

#define RELAY_BAT   HIGH    // Doi thanh LOW neu relay kich muc thap
#define RELAY_TAT   LOW     // Doi thanh HIGH neu relay kich muc thap

// ===== NUT BAO CHAY =====
#define NUT_NHAN          LOW     // Nhan = noi GND
#define NUT_CHONG_DOI_MS  50UL
#define NUT_KIEU_GIU      0       // 0: bam de BAT, bam lan nua de TAT
                                  // 1: chi bao khi DANG GIU nut, tha ra la tat

// ===== NGUONG (ADC 12 bit: 0 - 4095) - CAN HIEU CHINH THUC TE =====
#define LUA_NGUONG     1500   // Cam bien lua: gia tri GIAM khi co lua -> chay khi < nguong
#define MQ2_NGUONG     2800   // MQ2:   gia tri TANG khi co khoi/gas -> chay khi > nguong
#define MQ135_NGUONG   2800   // MQ135: gia tri TANG khi khong khi ban -> chay khi > nguong

#define THOI_GIAN_SAY_MQ   60000UL   // 60s dau bo qua MQ2/MQ135 (cam bien chua nong)

// ===== CHU KY =====
#define CHU_KY_DOC      200UL
#define CHU_KY_GUI      500UL
#define CHU_KY_IN       1000UL
#define TIMEOUT_NHAN    3000UL    // Mat goi tin qua 3s -> coi nhu ben kia khong chay
#define CHU_KY_DO_KENH  30000UL   // Mat ket noi thi 30s do lai kenh 1 lan

// Chong nhieu: phai vuot nguong lien tiep moi bao, het lien tiep moi tat
#define SO_LAN_BAT   3     // 3 x 200ms = 0.6s
#define SO_LAN_TAT   10    // 10 x 200ms = 2s

// ===== GOI TIN DUNG CHUNG CHO CA 2 MACH =====
#define NN_LUA     0x01
#define NN_MQ2     0x02
#define NN_MQ135   0x04
#define NN_NUT     0x08

typedef struct __attribute__((packed)) {
  uint8_t  chay;         // 1 = mach GUI dang phat hien chay tai cho no
  uint8_t  nguyenNhan;   // Bit 0: lua, bit 1: MQ2, bit 2: MQ135, bit 3: nut bam
  uint16_t lua;          // Gia tri tho (mach chinh co the bo qua)
  uint16_t mq2;
  uint16_t mq135;
} GoiTin;

// ===== BIEN =====
int rawLua = 0, rawMQ2 = 0, rawMQ135 = 0;

bool    chayCamBien = false;   // Cam bien vuot nguong (da chong nhieu)
uint8_t nnCamBien   = 0;
uint8_t demBat = 0, demTat = 0;

bool nutBaoDong = false;       // Nut dang yeu cau canh bao
bool nutOnDinh  = !NUT_NHAN, nutCuoi = !NUT_NHAN;
unsigned long tNutDoi = 0;

bool    chayTaiCho = false;    // = chayCamBien HOAC nutBaoDong
uint8_t nguyenNhan = 0;

volatile bool          chayTuXa   = false;
volatile bool          daNhanGoi  = false;
volatile unsigned long tNhan      = 0;

unsigned long tDoc = 0, tGui = 0, tIn = 0, tDoKenh = 0;

// =============================================================
// ===== KENH WIFI =====
// =============================================================
// Quet tim router de lay kenh. Tra ve 0 neu khong thay.
uint8_t timKenh()
{
  uint8_t kenh = 0;
  int n = WiFi.scanNetworks();

  for (int i = 0; i < n; i++)
  {
    if (WiFi.SSID(i) == WIFI_SSID)
    {
      kenh = WiFi.channel(i);
      break;
    }
  }

  WiFi.scanDelete();
  return kenh;
}

void datKenh(uint8_t kenh)
{
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(kenh, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
}

void doVaDatKenh()
{
  uint8_t kenh = timKenh();

  if (kenh == 0)
  {
    kenh = KENH_MAC_DINH;
    Serial.printf("Khong thay WiFi \"%s\" -> dung kenh mac dinh %d\n", WIFI_SSID, kenh);
  }
  else
  {
    Serial.printf("WiFi \"%s\" o kenh %d\n", WIFI_SSID, kenh);
  }

  datKenh(kenh);
}

// =============================================================
// ===== ESP-NOW =====
// =============================================================
void xuLyGoiNhan(const uint8_t *mac, const uint8_t *data, int len)
{
  // Chi nhan tu mach chinh, dung kich thuoc
  if (memcmp(mac, macChinh, 6) != 0)
    return;
  if (len < 1)
    return;

  chayTuXa  = (data[0] == 1);   // Byte dau la co "chay"
  daNhanGoi = true;
  tNhan     = millis();
}

// Core ESP32 Arduino 3.x doi kieu ham callback
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onNhan(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
  xuLyGoiNhan(info->src_addr, data, len);
}
#else
void onNhan(const uint8_t *mac, const uint8_t *data, int len)
{
  xuLyGoiNhan(mac, data, len);
}
#endif

bool khoiDongEspNow()
{
  if (esp_now_init() != ESP_OK)
  {
    Serial.println("ESP-NOW INIT LOI");
    return false;
  }

  esp_now_register_recv_cb(onNhan);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, macChinh, 6);
  peer.channel = 0;          // 0 = dung kenh hien tai
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK)
  {
    Serial.println("ESP-NOW THEM PEER LOI");
    return false;
  }

  Serial.println("ESP-NOW OK");
  return true;
}

void guiGoi()
{
  GoiTin g;
  g.chay       = chayTaiCho ? 1 : 0;   // CHI gui trang thai cua chinh mach phu
  g.nguyenNhan = nguyenNhan;
  g.lua        = rawLua;
  g.mq2        = rawMQ2;
  g.mq135      = rawMQ135;

  esp_now_send(macChinh, (uint8_t *)&g, sizeof(g));
}

// =============================================================
// ===== NUT BAO CHAY =====
// =============================================================
void docNut()
{
  bool doc = digitalRead(NUT_PIN);

  if (doc != nutCuoi)
  {
    nutCuoi = doc;
    tNutDoi = millis();
  }

  // Trang thai on dinh du lau moi chap nhan (chong doi phim)
  if (millis() - tNutDoi >= NUT_CHONG_DOI_MS && doc != nutOnDinh)
  {
    nutOnDinh = doc;

#if NUT_KIEU_GIU
    // Bao khi dang giu, tha ra la tat
    nutBaoDong = (nutOnDinh == NUT_NHAN);
    Serial.println(nutBaoDong ? ">>> NUT: BAT CANH BAO" : ">>> NUT: TAT CANH BAO");
#else
    // Moi lan bam dao trang thai
    if (nutOnDinh == NUT_NHAN)
    {
      nutBaoDong = !nutBaoDong;
      Serial.println(nutBaoDong ? ">>> NUT: BAT CANH BAO" : ">>> NUT: TAT CANH BAO");
    }
#endif
  }
}

// =============================================================
// ===== CAM BIEN =====
// =============================================================
int docTrungBinh(int pin)
{
  long tong = 0;
  for (int i = 0; i < 8; i++)
    tong += analogRead(pin);
  return tong / 8;
}

void docCamBien()
{
  rawLua   = docTrungBinh(LUA_PIN);
  rawMQ2   = docTrungBinh(MQ2_PIN);
  rawMQ135 = docTrungBinh(MQ135_PIN);

  bool mqSanSang = (millis() >= THOI_GIAN_SAY_MQ);

  uint8_t nn = 0;
  if (rawLua < LUA_NGUONG)                    nn |= NN_LUA;
  if (mqSanSang && rawMQ2   > MQ2_NGUONG)     nn |= NN_MQ2;
  if (mqSanSang && rawMQ135 > MQ135_NGUONG)   nn |= NN_MQ135;

  // Chong nhieu
  if (nn != 0)
  {
    demTat = 0;
    if (demBat < SO_LAN_BAT) demBat++;

    if (demBat >= SO_LAN_BAT)
    {
      if (!chayCamBien)
        Serial.println(">>> PHAT HIEN CHAY TAI MACH PHU");
      chayCamBien = true;
      nnCamBien   = nn;
    }
  }
  else
  {
    demBat = 0;
    if (demTat < SO_LAN_TAT) demTat++;

    if (demTat >= SO_LAN_TAT)
    {
      if (chayCamBien)
        Serial.println(">>> MACH PHU HET CHAY");
      chayCamBien = false;
      nnCamBien   = 0;
    }
  }
}

// =============================================================
void setup()
{
  // Tat coi ngay tu dau
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_TAT);

  // Nut bao chay
  pinMode(NUT_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);

  analogReadResolution(12);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  Serial.print("MAC mach phu: ");
  Serial.println(WiFi.macAddress());

  doVaDatKenh();
  khoiDongEspNow();

  tDoKenh = millis();
}

void loop()
{
  unsigned long now = millis();

  // ===== NUT BAO CHAY =====
  docNut();

  // ===== DOC CAM BIEN + TU XU LY NGUONG =====
  if (now - tDoc >= CHU_KY_DOC)
  {
    tDoc = now;
    docCamBien();
  }

  // ===== TONG HOP: cam bien HOAC nut =====
  chayTaiCho = chayCamBien || nutBaoDong;
  nguyenNhan = nnCamBien | (nutBaoDong ? NN_NUT : 0);

  // ===== KIEM TRA KET NOI VOI MACH CHINH =====
  bool matKetNoi = !daNhanGoi || (millis() - tNhan > TIMEOUT_NHAN);
  if (matKetNoi)
    chayTuXa = false;

  // ===== RELAY COI =====
  bool batCoi = chayTaiCho || chayTuXa;
  digitalWrite(RELAY_PIN, batCoi ? RELAY_BAT : RELAY_TAT);

  // ===== GUI SANG MACH CHINH =====
  if (now - tGui >= CHU_KY_GUI)
  {
    tGui = now;
    guiGoi();
  }

  // ===== MAT KET NOI LAU -> DO LAI KENH (router co the da doi kenh) =====
  // Khong do khi dang chay tai cho de khong lam cham viec doc cam bien
  if (matKetNoi && !chayTaiCho && millis() - tDoKenh >= CHU_KY_DO_KENH)
  {
    Serial.println("Mat ket noi mach chinh -> do lai kenh");
    doVaDatKenh();
    tDoKenh = millis();
  }
  if (!matKetNoi)
    tDoKenh = millis();

  // ===== IN DEBUG =====
  if (now - tIn >= CHU_KY_IN)
  {
    tIn = now;
    Serial.printf("Lua=%d MQ2=%d MQ135=%d Nut=%d | TaiCho=%d TuXa=%d Coi=%d | %s%s\n",
                  rawLua, rawMQ2, rawMQ135, nutBaoDong,
                  chayTaiCho, (int)chayTuXa, batCoi,
                  matKetNoi ? "MAT KET NOI" : "Da ket noi",
                  millis() < THOI_GIAN_SAY_MQ ? " | Dang say MQ" : "");
  }
}
