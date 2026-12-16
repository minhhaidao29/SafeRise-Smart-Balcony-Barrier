/*
 * Doc cam bien + RTC DS3231 + LCD 20x04 I2C + UART ESP32 + SIM EG800K
 * Board: Arduino Nano
 *
 * I2C (LCD + DS3231): SDA = A4, SCL = A5
 * UART ESP32: D2 = RX (nhan tu ESP32 GPIO25)
 *             D3 = TX (gui sang ESP32 GPIO34)
 * SIM EG800K: D11 = RX Nano (noi TX module)
 *             D12 = TX Nano (noi RX module)
 * COI:        A2  (kich muc HIGH, keu 3 giay ngay khi co canh bao, truoc khi gui SMS)
 *
 * Chuoi gui sang ESP32:
 *   KC,Gio,Khoi,Mua,Lua
 *
 * Chuoi nhan tu ESP32 (moi 500ms):  CB:x
 *   x = 0 Binh thuong
 *       1 Gio > 10 m/s
 *       2 Co mua
 *       3 Co nguoi + sieu am < 10 cm
 *       4 Co lua
 *       5 Khoi vuot nguong
 *       6 Dong rao bang nut 1
 *       7 Co rung
 *       8 Mach phu bao chay
 *
 * CU NHAN DUOC CANH BAO (CB:1..8) -> HU COI 3 GIAY TRUOC -> ROI GUI SMS.
 * Nhan tiep thi lai gui tiep, khong chan trung loai, khong cho 60 giay.
 */

#include <Wire.h>
#include <SoftwareSerial.h>
#include <LiquidCrystal_I2C.h>
#include <RTClib.h>

// ===== CHAN =====
#define UART_RX   2
#define UART_TX   3

#define SIM_RX    11   // Nano nhan  <- TX module SIM
#define SIM_TX    12   // Nano gui   -> RX module SIM

#define TRIG_PIN  5
#define ECHO_PIN  6

#define GIO_PIN   A0
#define KHOI_PIN  A1
#define MUA_PIN   A3
#define LUA_PIN   A6

#define COI_PIN   A2

#define LCD_ADDR  0x27
#define CHU_KY    500

// Mat ket noi ESP32 qua thoi gian nay -> coi nhu binh thuong
#define CB_TIMEOUT 5000UL

// ===== CAU HINH COI =====
#define COI_THOI_GIAN  3000UL   // Keu 3 giay roi tat
#define COI_BAT        HIGH     // Doi thanh LOW neu module coi kich muc thap
#define COI_TAT        LOW      // Doi thanh HIGH neu module coi kich muc thap

// ===== CAU HINH SMS =====
const char SDT[] = "+84XXXXXXXXX";   // <<< DOI THANH SO DIEN THOAI NHAN SMS

// Khoang cach toi thieu giua 2 tin nhan.
// 0 = cu nhan canh bao la gui, khong gioi han.
// Muon do ton tien thi doi thanh vd 60000UL (60 giay).
#define SMS_CACH_NHAU     0UL

SoftwareSerial espSerial(UART_RX, UART_TX);
SoftwareSerial simSerial(SIM_RX, SIM_TX);
LiquidCrystal_I2C lcd(LCD_ADDR, 20, 4);
RTC_DS3231 rtc;

bool rtcOK = false;
bool simOK = false;

// ===== NHAN CANH BAO TU ESP32 =====
char    bufEsp[16];
uint8_t idxEsp = 0;

int maCanhBao = 0;               // Ma dang hien thi tren LCD
int maCho = 0;                   // Ma vua nhan, dang cho gui SMS + hu coi
unsigned long tNhanCB = 0;

// ===== TRANG THAI COI =====
bool coiDangKeu = false;
unsigned long tBatCoi = 0;

// ===== TRANG THAI SMS =====
unsigned long tGuiSMS = 0;       // Lan cuoi gui SMS
bool daGuiLanNao = false;

// =============================================================
// ===== COI =====
// =============================================================
void batCoi()
{
  digitalWrite(COI_PIN, COI_BAT);
  coiDangKeu = true;
  tBatCoi = millis();
}

// Goi lien tuc de tat coi khi du 3 giay
void capNhatCoi()
{
  if (coiDangKeu && millis() - tBatCoi >= COI_THOI_GIAN)
  {
    digitalWrite(COI_PIN, COI_TAT);
    coiDangKeu = false;
  }
}

// =============================================================
// ===== CAM BIEN =====
// =============================================================
float docKhoangCach()
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long t = pulseIn(ECHO_PIN, HIGH, 30000);

  if (t == 0)
    return -1;

  return t * 0.0343 / 2.0;
}

void fmt(float v, char *out)
{
  if (isnan(v))
    v = -1;

  dtostrf(v, 1, 1, out);
}

// =============================================================
// ===== CHUYEN DOI DON VI (giong cong thuc ben ESP32) =====
// =============================================================
#define KHOI_V_SACH     0.40f    // Dien ap khi khong khi sach
#define KHOI_V_MAX      4.50f
#define KHOI_PPM_MIN    10.0f
#define KHOI_PPM_MAX    1000.0f

#define GIO_MAX_MS      30.0f    // 0-5V <-> 0-30 m/s

#define MUA_ADC_KHO     1023.0f
#define MUA_ADC_UOT     300.0f

#define LUA_ADC_KHONG   1023.0f
#define LUA_ADC_MAX     100.0f

float mapClamp(float x, float inMin, float inMax, float outMin, float outMax)
{
  float y = (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
  float lo = min(outMin, outMax);
  float hi = max(outMin, outMax);
  if (y < lo) y = lo;
  if (y > hi) y = hi;
  return y;
}

float doiGio(int raw)    // m/s, 0-30
{
  return mapClamp(raw, 0.0f, 1023.0f, 0.0f, GIO_MAX_MS);
}

float doiKhoi(int raw)   // ppm
{
  float v = raw * 5.0f / 1023.0f;
  return mapClamp(v, KHOI_V_SACH, KHOI_V_MAX, KHOI_PPM_MIN, KHOI_PPM_MAX);
}

float doiMua(int raw)    // %
{
  return mapClamp(raw, MUA_ADC_KHO, MUA_ADC_UOT, 0.0f, 100.0f);
}

float doiLua(int raw)    // %
{
  return mapClamp(raw, LUA_ADC_KHONG, LUA_ADC_MAX, 0.0f, 100.0f);
}

// =============================================================
// ===== NHAN MA CANH BAO TU ESP32 =====
// =============================================================
void docESP()
{
  while (espSerial.available())
  {
    char ch = espSerial.read();

    if (ch == '\r')
      continue;

    if (ch == '\n')
    {
      bufEsp[idxEsp] = '\0';

      // Chi nhan dung dang "CB:x" voi x la 1 chu so
      if (idxEsp == 4 && strncmp(bufEsp, "CB:", 3) == 0 && isDigit(bufEsp[3]))
      {
        int ma = bufEsp[3] - '0';

        if (ma >= 0 && ma <= 8)
        {
          if (ma != maCanhBao)
          {
            Serial.print(F("Canh bao moi: "));
            Serial.println(ma);
          }

          maCanhBao = ma;
          tNhanCB = millis();

          // CU NHAN DUOC CANH BAO LA XEP HANG GUI SMS
          // (coi duoc bat trong xuLySMS, ngay truoc khi gui SMS)
          if (ma != 0)
            maCho = ma;
        }
      }

      idxEsp = 0;
    }
    else if (idxEsp < sizeof(bufEsp) - 1)
    {
      bufEsp[idxEsp++] = ch;
    }
    else
    {
      idxEsp = 0;
    }
  }

  if (millis() - tNhanCB > CB_TIMEOUT)
    maCanhBao = 0;
}

const char* chuoiCanhBao(int ma)
{
  switch (ma)
  {
    case 1: return "CANH BAO: GIO MANH  ";
    case 2: return "CANH BAO: CO MUA    ";
    case 3: return "CANH BAO: CO NGUOI  ";
    case 4: return "CANH BAO: CO LUA !! ";
    case 5: return "CANH BAO: KHOI CAO  ";
    case 6: return "CANH BAO: DONG RAO  ";
    case 7: return "CANH BAO: CO RUNG   ";
    case 8: return "CANH BAO: CHAY M.PHU";
  }
  return "";
}

// =============================================================
// ===== SIM EG800K =====
// =============================================================

// Cho module tra ve chuoi mong doi trong thoi gian timeout
bool choPhanHoi(const char *mongDoi, unsigned long timeout)
{
  char buf[64];
  uint8_t i = 0;
  buf[0] = '\0';

  unsigned long t = millis();

  while (millis() - t < timeout)
  {
    // Van tat coi dung 3 giay du dang cho module SIM
    capNhatCoi();

    while (simSerial.available())
    {
      char c = simSerial.read();
      Serial.write(c);   // In ra de debug

      if (i >= sizeof(buf) - 1)
      {
        // Day bo dem -> giu lai nua sau
        memmove(buf, buf + 32, i - 32);
        i -= 32;
      }
      buf[i++] = c;
      buf[i] = '\0';

      if (strstr(buf, mongDoi))
        return true;
    }
  }
  return false;
}

bool guiAT(const char *lenh, const char *mongDoi, unsigned long timeout)
{
  while (simSerial.available())
    simSerial.read();

  simSerial.println(lenh);
  return choPhanHoi(mongDoi, timeout);
}

void khoiDongSIM()
{
  lcd.setCursor(0, 1);
  lcd.print(F(" KHOI DONG SIM...   "));

  // EG800K mac dinh 115200 -> doi ve 9600 cho SoftwareSerial on dinh
  simSerial.begin(115200);
  delay(3000);
  simSerial.println(F("AT+IPR=9600;&W"));
  delay(500);

  simSerial.begin(9600);
  simSerial.listen();
  delay(500);

  simOK = false;
  for (int lan = 0; lan < 5 && !simOK; lan++)
  {
    simOK = guiAT("AT", "OK", 1000);
  }

  if (simOK)
  {
    guiAT("ATE0", "OK", 1000);              // Tat echo
    guiAT("AT+CMGF=1", "OK", 1000);         // Che do SMS van ban
    guiAT("AT+CSCS=\"GSM\"", "OK", 1000);   // Bo ky tu GSM
    Serial.println(F("\nSIM OK"));
    lcd.setCursor(0, 1);
    lcd.print(F("      SIM OK        "));
  }
  else
  {
    Serial.println(F("\nSIM LOI"));
    lcd.setCursor(0, 1);
    lcd.print(F(" SIM KHONG PHAN HOI "));
  }

  delay(1000);
  lcd.clear();

  // Quay lai nghe ESP32
  espSerial.listen();
}

// Tao noi dung SMS neu ro nguyen nhan
void taoNoiDungSMS(int ma, char *out, size_t n)
{
  const char *p;

  switch (ma)
  {
    case 1: p = PSTR("CANH BAO GIO MANH: Toc do gio vuot 10 m/s. Rao da duoc dong tu dong."); break;
    case 2: p = PSTR("CANH BAO MUA: Cam bien phat hien co mua. Rao da duoc dong tu dong."); break;
    case 3: p = PSTR("CANH BAO NGUOI: Phat hien co nguoi den gan rao (khoang cach < 10 cm). Rao da duoc dong tu dong."); break;
    case 4: p = PSTR("CANH BAO CHAY: Cam bien phat hien co lua! Rao da duoc mo thoat hiem. Hay kiem tra ngay."); break;
    case 5: p = PSTR("CANH BAO KHOI: Nong do khoi vuot nguong 300 ppm! Rao da duoc mo thoat hiem. Hay kiem tra ngay."); break;
    case 6: p = PSTR("THONG BAO: Rao da duoc dong bang nut 1 tren ung dung."); break;
    case 7: p = PSTR("CANH BAO RUNG: Phat hien rung dong tai rao. Rao da duoc dong tu dong."); break;
    case 8: p = PSTR("CANH BAO NGUY HIEM TU XA"); break;
    default: p = PSTR("CANH BAO: Khong ro nguyen nhan."); break;
  }

  strncpy_P(out, p, n - 1);
  out[n - 1] = '\0';

  if (rtcOK)
  {
    DateTime now = rtc.now();
    char tg[32];
    snprintf(tg, sizeof(tg), " Luc %02d:%02d %02d/%02d/%04d",
             now.hour(), now.minute(),
             now.day(), now.month(), now.year());
    strncat(out, tg, n - strlen(out) - 1);
  }
}

bool guiSMS(const char *noiDung)
{
  if (!simOK)
    return false;

  simSerial.listen();

  lcd.setCursor(0, 0);
  lcd.print(F("  DANG GUI SMS...   "));

  bool ok = false;

  while (simSerial.available())
    simSerial.read();

  simSerial.print(F("AT+CMGS=\""));
  simSerial.print(SDT);
  simSerial.println(F("\""));

  if (choPhanHoi(">", 5000))
  {
    simSerial.print(noiDung);
    simSerial.write(26);                 // Ctrl+Z ket thuc tin nhan
    ok = choPhanHoi("+CMGS", 20000);
  }

  Serial.println(ok ? F("\n>>> GUI SMS OK") : F("\n>>> GUI SMS LOI"));

  // Phong truong hop coi lan truoc chua du 3 giay
  capNhatCoi();

  // Quay lai nghe ESP32, tranh bi timeout canh bao trong luc gui
  espSerial.listen();
  idxEsp = 0;              // Bo du lieu do dang truoc khi chuyen cong
  tNhanCB = millis();

  return ok;
}

// Cu co canh bao dang cho -> hu coi truoc -> roi gui SMS
void xuLySMS()
{
  if (maCho == 0)
    return;

  int ma = maCho;
  maCho = 0;

  // Gioi han tan suat (chi co tac dung khi SMS_CACH_NHAU > 0)
  if (SMS_CACH_NHAU > 0 && daGuiLanNao && millis() - tGuiSMS < SMS_CACH_NHAU)
    return;

  char sms[160];
  taoNoiDungSMS(ma, sms, sizeof(sms));

  Serial.print(F("SMS: "));
  Serial.println(sms);

  // 1) HU COI TRUOC (keu 3 giay, tu tat trong luc dang gui SMS)
  batCoi();

  // 2) ROI MOI GUI SMS
  guiSMS(sms);
  tGuiSMS = millis();
  daGuiLanNao = true;
}

// =============================================================
// ===== MAN HINH KHOI DONG =====
// =============================================================
void manHinhChao()
{
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(F("********************"));

  lcd.setCursor(0, 1);
  lcd.print(F("  HE THONG GIAM SAT "));

  lcd.setCursor(0, 2);
  lcd.print(F("   MOI TRUONG V1.0  "));

  lcd.setCursor(0, 3);
  lcd.print(F("********************"));

  delay(2000);

  lcd.clear();
}

void setup()
{
  // Tat coi ngay tu dau
  pinMode(COI_PIN, OUTPUT);
  digitalWrite(COI_PIN, COI_TAT);

  Serial.begin(9600);
  espSerial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  lcd.init();
  lcd.backlight();

  manHinhChao();

  rtcOK = rtc.begin();

  if (rtcOK && rtc.lostPower())
  {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  khoiDongSIM();
}

void loop()
{
  // Doc canh bao tu ESP32 lien tuc
  docESP();

  // Tat coi khi du 3 giay
  capNhatCoi();

  // Co canh bao -> hu coi -> gui SMS
  xuLySMS();

  static unsigned long lanTruoc = 0;

  if (millis() - lanTruoc < CHU_KY)
    return;

  lanTruoc = millis();

  // ==============================
  // DOC CAM BIEN
  // ==============================
  float kc = docKhoangCach();

  int gio  = analogRead(GIO_PIN);
  int khoi = analogRead(KHOI_PIN);
  int mua  = analogRead(MUA_PIN);
  int lua  = analogRead(LUA_PIN);

  // ==============================
  // GUI UART SANG ESP32
  // ==============================
  char sKC[8];
  char data[64];

  fmt(kc, sKC);

  snprintf(data, sizeof(data), "%s,%d,%d,%d,%d",
           sKC, gio, khoi, mua, lua);

  espSerial.println(data);
  Serial.println(data);

  // ==============================
  // HIEN THI LCD
  // ==============================
  char line[21];

  // ===== HANG 1: CANH BAO hoac GIO + NGAY =====
  lcd.setCursor(0, 0);

  if (maCanhBao != 0)
  {
    lcd.print(chuoiCanhBao(maCanhBao));
  }
  else if (rtcOK)
  {
    DateTime now = rtc.now();

    snprintf(line, sizeof(line), "%02d:%02d:%02d %02d/%02d/%04d",
             now.hour(), now.minute(), now.second(),
             now.day(), now.month(), now.year());

    lcd.print(line);
  }
  else
  {
    lcd.print(F("   LOI RTC DS3231   "));
  }

  // ===== DOI SANG DON VI DE HIEN THI =====
  // (UART sang ESP32 van gui gia tri tho nhu cu)
  float gioMS   = doiGio(gio);
  int   khoiPPM = (int)(doiKhoi(khoi) + 0.5f);
  int   muaPct  = (int)(doiMua(mua) + 0.5f);
  int   luaPct  = (int)(doiLua(lua) + 0.5f);

  // ===== HANG 2: KHOANG CACH + GIO (m/s) =====
  char sGio[8];
  dtostrf(gioMS, 4, 1, sGio);

  if (kc < 0)
    snprintf(line, sizeof(line), "KC:---cm Gio:%sm/s", sGio);
  else
    snprintf(line, sizeof(line), "KC:%3dcm Gio:%sm/s", (int)kc, sGio);

  lcd.setCursor(0, 1);
  lcd.print(line);

  // ===== HANG 3: KHOI (ppm) =====
  snprintf(line, sizeof(line), "Khoi:%5d ppm      ", khoiPPM);
  lcd.setCursor(0, 2);
  lcd.print(line);

  // ===== HANG 4: MUA (%) + LUA (%) =====
  snprintf(line, sizeof(line), "Mua:%3d%% Lua:%3d%%   ", muaPct, luaPct);
  lcd.setCursor(0, 3);
  lcd.print(line);
}
