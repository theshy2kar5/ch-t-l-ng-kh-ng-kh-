#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <HardwareSerial.h>
#include <TinyGPS++.h>
#include <ThreeWire.h>
#include <RtcDS1302.h>
#include <math.h>

// ================================================================
//  CẤU HÌNH CHÂN
// ================================================================
#define PIN_MQ135      34
#define PIN_DHT11       4
#define PIN_LED         2
#define PMS_RX         16
#define PMS_TX         17
#define GPS_RX         26
#define GPS_TX         27
#define RTC_CLK        18
#define RTC_DAT        19
#define RTC_RST        23
#define OLED_WIDTH    128
#define OLED_HEIGHT    64

// ================================================================
//  ⚠️ SET GIỜ RTC:
//  Bước 1: đổi thành true → upload
//  Bước 2: đổi lại false  → upload lần 2
// ================================================================
#define SET_RTC_TIME  false

// ================================================================
//  NGƯỠNG CẢNH BÁO
// ================================================================
#define MQ135_PPM_WARN  1000
#define PM25_WARN         75
#define TEMP_WARN         40
#define HUMID_WARN        90
#define MQ135_MIN_VALID  100
#define MQ135_MAX_VALID 3800

// ================================================================
//  KHỞI TẠO
// ================================================================
Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
DHT dht(PIN_DHT11, DHT11);
HardwareSerial pmsSerial(2);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
ThreeWire rtcWire(RTC_DAT, RTC_CLK, RTC_RST);
RtcDS1302<ThreeWire> rtc(rtcWire);

// ================================================================
//  BIẾN DỮ LIỆU
// ================================================================
float    g_temp      = 0;
float    g_humid     = 0;
int      g_mq135Raw  = 0;
float    g_mq135Ppm  = 0;
uint16_t g_pm25      = 0;
uint16_t g_pm10      = 0;
double   g_lat       = 0;
double   g_lng       = 0;
String   g_time      = "--:--:--";
String   g_date      = "--/--/--";

bool g_dhtOK   = false;
bool g_pmsOK   = false;
bool g_gpsOK   = false;
bool g_rtcOK   = false;
bool g_mq135OK = false;
bool g_alert   = false;

uint8_t  g_page      = 0;
uint32_t g_lastPage  = 0;
uint32_t g_lastRead  = 0;
uint32_t g_lastBlink = 0;
bool     g_ledState  = false;

// DHT thử nhiều lần
float    g_dhtRetryTemp  = NAN;
float    g_dhtRetryHumid = NAN;

// ================================================================
//  ĐỌC PMS5003
// ================================================================
bool readPMS() {
  while (pmsSerial.available()) pmsSerial.read();
  delay(100);
  uint32_t t = millis();
  while (millis() - t < 2000) {
    if (pmsSerial.available() >= 32) {
      if (pmsSerial.read() == 0x42 && pmsSerial.peek() == 0x4D) {
        pmsSerial.read();
        uint8_t buf[28];
        for (int i = 0; i < 28; i++) {
          while (!pmsSerial.available());
          buf[i] = pmsSerial.read();
        }
        uint16_t csum = 0x42 + 0x4D;
        for (int i = 0; i < 26; i++) csum += buf[i];
        uint16_t rx = ((uint16_t)buf[26] << 8) | buf[27];
        if (csum == rx) {
          g_pm25 = ((uint16_t)buf[6] << 8) | buf[7];
          g_pm10 = ((uint16_t)buf[8] << 8) | buf[9];
          return true;
        }
      }
    }
  }
  return false;
}

// ================================================================
//  MQ135 → PPM
// ================================================================
float calcPPM(int raw) {
  if (raw < MQ135_MIN_VALID || raw > MQ135_MAX_VALID) return -1;
  float v   = raw * (3.3f / 4095.0f);
  if (v < 0.01f) return 0;
  float rs  = ((3.3f - v) / v) * 10.0f;
  float ppm = 116.6020682f * powf(rs / 10.0f, -2.769034857f);
  return constrain(ppm, 0.0f, 5000.0f);
}

// ================================================================
//  ĐỌC DHT11 - thử 3 lần
// ================================================================
bool readDHT() {
  for (int attempt = 0; attempt < 3; attempt++) {
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h) && t > -10 && t < 80 && h >= 0 && h <= 100) {
      g_temp  = t;
      g_humid = h;
      return true;
    }
    delay(500); // DHT11 cần ít nhất 1-2 giây giữa các lần đọc
  }
  return false;
}

// ================================================================
//  ĐỌC CẢM BIẾN
// ================================================================
void readSensors() {
  // MQ135
  long sum = 0;
  for (int i = 0; i < 5; i++) { sum += analogRead(PIN_MQ135); delay(5); }
  g_mq135Raw = sum / 5;
  float ppm  = calcPPM(g_mq135Raw);
  if (ppm >= 0) { g_mq135Ppm = ppm; g_mq135OK = true; }
  else           { g_mq135OK = false; }

  // DHT11
  g_dhtOK = readDHT();

  // PMS5003
  g_pmsOK = readPMS();

  // GPS
  uint32_t s = millis();
  while (millis() - s < 400) {
    while (gpsSerial.available()) gps.encode(gpsSerial.read());
  }
  if (gps.location.isValid() && gps.location.age() < 2000) {
    g_lat = gps.location.lat(); g_lng = gps.location.lng(); g_gpsOK = true;
  } else { g_gpsOK = false; }

  // RTC
  if (rtc.IsDateTimeValid()) {
    RtcDateTime now = rtc.GetDateTime();
    char tb[12], db[12];
    snprintf(tb, 12, "%02d:%02d:%02d", now.Hour(), now.Minute(), now.Second());
    snprintf(db, 12, "%02d/%02d/%02d", now.Day(), now.Month(), now.Year() % 100);
    g_time = String(tb); g_date = String(db); g_rtcOK = true;
  }

  // Cảnh báo
  g_alert = (g_mq135OK && g_mq135Ppm > MQ135_PPM_WARN) ||
            (g_pmsOK   && g_pm25      > PM25_WARN)      ||
            (g_dhtOK   && g_temp      > TEMP_WARN)       ||
            (g_dhtOK   && g_humid     > HUMID_WARN);
}

// ================================================================
//  THANH TIẾN TRÌNH
// ================================================================
void drawBar(int x, int y, int w, int h, float val, float maxVal) {
  oled.drawRect(x, y, w, h, WHITE);
  int fill = constrain((int)((val / maxVal) * (w - 2)), 0, w - 2);
  if (fill > 0) oled.fillRect(x + 1, y + 1, fill, h - 2, WHITE);
}

// ================================================================
//  TRANG 0: TỔNG QUAN
//  Layout rõ ràng, 2 cột
// ================================================================
void drawPage0() {
  oled.clearDisplay();

  // === HEADER ===
  oled.fillRect(0, 0, 128, 13, WHITE);
  oled.setTextColor(BLACK);
  oled.setTextSize(1);
  oled.setCursor(10, 3);
  oled.print("GIAM SAT KHONG KHI");
  oled.setTextColor(WHITE);

  // === NHIỆT ĐỘ ===
  oled.setCursor(0, 16);
  oled.print("T:");
  if (g_dhtOK) {
    oled.print(g_temp, 1);
    oled.print((char)247); // ký tự °
    oled.print("C");
  } else {
    oled.print("No DHT");
  }

  // === ĐỘ ẨM ===
  oled.setCursor(68, 16);
  oled.print("H:");
  if (g_dhtOK) {
    oled.print(g_humid, 0);
    oled.print("%");
  } else {
    oled.print("--");
  }

  // Đường kẻ ngang
  oled.drawLine(0, 26, 128, 26, WHITE);

  // === MQ135 ===
  oled.setCursor(0, 29);
  oled.print("CO2:");
  if (g_mq135OK) {
    oled.print((int)g_mq135Ppm);
    oled.print("ppm");
  } else {
    oled.print("--ppm");
  }

  // === PM2.5 ===
  oled.setCursor(68, 29);
  oled.print("PM:");
  if (g_pmsOK) {
    oled.print(g_pm25);
  } else {
    oled.print("--");
  }

  // Đường kẻ ngang
  oled.drawLine(0, 40, 128, 40, WHITE);

  // === THỜI GIAN ===
  oled.setCursor(0, 43);
  if (g_rtcOK) {
    oled.print(g_date);
    oled.print("  ");
    oled.print(g_time);
  } else {
    oled.print("RTC: Chua set gio");
  }

  // === TRẠNG THÁI ===
  oled.setCursor(0, 55);
  oled.print("GPS:");
  oled.print(g_gpsOK ? "OK" : "...");
  oled.print(" PMS:");
  oled.print(g_pmsOK ? "OK" : "--");
  oled.print(" DHT:");
  oled.print(g_dhtOK ? "OK" : "!");

  // Icon cảnh báo
  if (g_alert) {
    oled.fillRect(114, 14, 14, 11, WHITE);
    oled.setTextColor(BLACK);
    oled.setCursor(118, 15);
    oled.print("!");
    oled.setTextColor(WHITE);
  }

  oled.display();
}

// ================================================================
//  TRANG 1: CHẤT LƯỢNG KHÍ CHI TIẾT
// ================================================================
void drawPage1() {
  oled.clearDisplay();

  oled.fillRect(0, 0, 128, 13, WHITE);
  oled.setTextColor(BLACK);
  oled.setTextSize(1);
  oled.setCursor(18, 3);
  oled.print("CHAT LUONG KHI");
  oled.setTextColor(WHITE);

  // AQI
  const char* aqi;
  uint8_t barLen;
  if      (!g_pmsOK)      { aqi = "? CHUA CO DU LIEU"; barLen = 0;   }
  else if (g_pm25 <= 12)  { aqi = "* TOT";             barLen = 20;  }
  else if (g_pm25 <= 35)  { aqi = "~ TRUNG BINH";      barLen = 50;  }
  else if (g_pm25 <= 55)  { aqi = "! KEM";             barLen = 70;  }
  else if (g_pm25 <= 75)  { aqi = "!! XAU";            barLen = 90;  }
  else                    { aqi = "!!! NGUY HIEM";      barLen = 115; }

  oled.setCursor(0, 16);
  oled.print("AQI: ");
  oled.print(aqi);

  // PM2.5 + thanh bar
  oled.setCursor(0, 27);
  oled.print("PM2.5: ");
  oled.print(g_pmsOK ? String(g_pm25) : "--");
  oled.print(" ug/m3");

  if (g_pmsOK && barLen > 0) {
    drawBar(0, 36, 124, 7, g_pm25, 150);
  } else {
    oled.drawRect(0, 36, 124, 7, WHITE);
  }

  // PM10
  oled.setCursor(0, 46);
  oled.print("PM10:  ");
  oled.print(g_pmsOK ? String(g_pm10) : "--");
  oled.print(" ug/m3");

  // CO2
  oled.setCursor(0, 56);
  oled.print("CO2eq: ");
  oled.print(g_mq135OK ? (String((int)g_mq135Ppm) + " ppm") : "-- (KT GPIO34)");

  oled.display();
}

// ================================================================
//  TRANG 2: NHIỆT ĐỘ / ĐỘ ẨM LỚN
// ================================================================
void drawPage2() {
  oled.clearDisplay();

  oled.fillRect(0, 0, 128, 13, WHITE);
  oled.setTextColor(BLACK);
  oled.setTextSize(1);
  oled.setCursor(20, 3);
  oled.print("NHIET DO & DO AM");
  oled.setTextColor(WHITE);

  if (g_dhtOK) {
    // Nhiệt độ to
    oled.setTextSize(2);
    oled.setCursor(0, 17);
    oled.print(g_temp, 1);
    oled.print((char)247);
    oled.print("C");

    // Độ ẩm to
    oled.setCursor(0, 37);
    oled.print(g_humid, 0);
    oled.print("% RH");
    oled.setTextSize(1);

    // Mức độ nhiệt
    oled.setCursor(85, 17);
    if      (g_temp < 20) oled.print("LANH");
    else if (g_temp < 28) oled.print("MAT");
    else if (g_temp < 35) oled.print("AM");
    else                  oled.print("NONG");

    // Mức độ ẩm
    oled.setCursor(85, 37);
    if      (g_humid < 30) oled.print("KHO");
    else if (g_humid < 60) oled.print("OK");
    else if (g_humid < 80) oled.print("AM");
    else                   oled.print("UOT");

  } else {
    oled.setTextSize(1);
    oled.setCursor(5, 22);
    oled.print("DHT11 chua ket noi!");
    oled.setCursor(5, 34);
    oled.print("Kiem tra:");
    oled.setCursor(5, 44);
    oled.print("VCC=3.3V  GND");
    oled.setCursor(5, 54);
    oled.print("DATA=GPIO4 + R10k");
  }

  oled.display();
}

// ================================================================
//  TRANG 3: GPS & THỜI GIAN
// ================================================================
void drawPage3() {
  oled.clearDisplay();

  oled.fillRect(0, 0, 128, 13, WHITE);
  oled.setTextColor(BLACK);
  oled.setTextSize(1);
  oled.setCursor(22, 3);
  oled.print("GPS & THOI GIAN");
  oled.setTextColor(WHITE);

  // Đồng hồ lớn
  oled.setTextSize(2);
  oled.setCursor(8, 16);
  oled.print(g_time);
  oled.setTextSize(1);

  oled.setCursor(28, 36);
  oled.print(g_date);

  oled.drawLine(0, 44, 128, 44, WHITE);

  // GPS
  oled.setCursor(0, 47);
  if (g_gpsOK) {
    oled.print("Lat: ");
    oled.print(g_lat, 5);
    oled.setCursor(0, 57);
    oled.print("Lng: ");
    oled.print(g_lng, 5);
  } else {
    oled.print("GPS: Dang tim tin hieu");
    oled.setCursor(0, 57);
    oled.print("Ve tinh: ");
    oled.print(gps.satellites.value());
  }

  oled.display();
}

// ================================================================
//  LED CẢNH BÁO
// ================================================================
void updateLED() {
  if (g_alert) {
    uint32_t now = millis();
    if (now - g_lastBlink >= 400) {
      g_lastBlink = now;
      g_ledState  = !g_ledState;
      digitalWrite(PIN_LED, g_ledState);
    }
  } else {
    g_ledState = false;
    digitalWrite(PIN_LED, LOW);
  }
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_LED, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED, HIGH); delay(100);
    digitalWrite(PIN_LED, LOW);  delay(100);
  }

  // OLED - thử cả 2 địa chỉ
  Wire.begin(21, 22);
  bool oledFound = false;
  uint8_t oledAddr = 0x3C;
  if (oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledFound = true; oledAddr = 0x3C;
  } else if (oled.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
    oledFound = true; oledAddr = 0x3D;
  }

  if (!oledFound) {
    Serial.println(F("[ERROR] OLED khong tim thay!"));
    while (true) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(200); }
  }
  Serial.printf("[OK] OLED tai 0x%02X\n", oledAddr);

  // Màn hình khởi động
  oled.clearDisplay();
  oled.setTextColor(WHITE);
  oled.setTextSize(1);
  oled.setCursor(15, 4);  oled.print("AIR MONITOR v4.0");
  oled.setCursor(28, 16); oled.print("ESP32 WROOM-32");
  oled.drawRect(0, 26, 128, 1, WHITE);
  oled.setCursor(0, 30);  oled.print("MQ135  DHT11  PM2.5");
  oled.setCursor(12, 40); oled.print("GPS   OLED  DS1302");
  oled.drawRect(0, 51, 128, 1, WHITE);
  oled.setCursor(22, 55); oled.print("Dang khoi dong...");
  oled.display();

  // DHT11 - khởi tạo và thử đọc nhiều lần
  dht.begin();
  delay(2000); // DHT11 cần ít nhất 2 giây sau khi bật nguồn
  Serial.println(F("[INFO] Dang doc DHT11..."));
  for (int i = 0; i < 5; i++) {
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    Serial.printf("  Lan %d: T=%.1f H=%.1f\n", i+1, t, h);
    if (!isnan(t) && !isnan(h) && t > -10 && t < 80) {
      g_temp = t; g_humid = h; g_dhtOK = true;
      Serial.printf("[OK] DHT11: %.1fC / %.1f%%\n", t, h);
      break;
    }
    delay(1000);
  }
  if (!g_dhtOK) {
    Serial.println(F("[WARN] DHT11: Khong doc duoc sau 5 lan thu!"));
    Serial.println(F("  Kiem tra: VCC=3.3V, GND, DATA->GPIO4"));
    Serial.println(F("  Bat buoc: Dien tro 10kOhm giua DATA va VCC!"));
  }

  // MQ135
  int rawTest = analogRead(PIN_MQ135);
  Serial.printf("[INFO] MQ135 raw: %d\n", rawTest);
  if (rawTest >= MQ135_MIN_VALID && rawTest <= MQ135_MAX_VALID) {
    g_mq135OK = true;
    Serial.println(F("[OK] MQ135 hop le. Can warmup ~10 phut."));
  } else if (rawTest > MQ135_MAX_VALID) {
    Serial.println(F("[WARN] MQ135 = 4095 → AO chua ket noi GPIO34!"));
  }

  // PMS5003
  pmsSerial.begin(9600, SERIAL_8N1, PMS_RX, PMS_TX);
  Serial.println(F("[OK] PMS5003 UART2"));

  // GPS
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  Serial.println(F("[OK] GPS UART1"));

  // RTC DS1302
  rtc.Begin();
  if (SET_RTC_TIME) {
    rtc.SetDateTime(RtcDateTime(__DATE__, __TIME__));
    Serial.println(F("[OK] RTC: Da set gio! Doi SET_RTC_TIME=false roi upload lai."));
  }
  if (!rtc.IsDateTimeValid()) {
    Serial.println(F("[WARN] RTC chua co gio → Doi SET_RTC_TIME=true roi upload 1 lan!"));
  } else {
    RtcDateTime now = rtc.GetDateTime();
    char tb[12], db[12];
    snprintf(tb, 12, "%02d:%02d:%02d", now.Hour(), now.Minute(), now.Second());
    snprintf(db, 12, "%02d/%02d/%02d", now.Day(), now.Month(), now.Year() % 100);
    g_time = String(tb); g_date = String(db); g_rtcOK = true;
    Serial.printf("[OK] RTC: %s %s\n", db, tb);
  }

  delay(1500);
  Serial.println(F("\n============================================"));
  Serial.println(F(" He thong san sang!"));
  Serial.println(F("============================================"));
  Serial.println(F("Date       Time       T      H      CO2    PM2.5  GPS"));
  Serial.println(F("----------------------------------------------------------"));
}

// ================================================================
//  LOOP
// ================================================================
void loop() {
  uint32_t now = millis();

  // Đọc cảm biến mỗi 3 giây
  if (now - g_lastRead >= 3000) {
    g_lastRead = now;
    readSensors();

    // Log đẹp hơn
    Serial.printf("%-10s %-9s %-6s %-6s %-6s %-6s %s\n",
      g_date.c_str(),
      g_time.c_str(),
      g_dhtOK   ? (String(g_temp,1)+"C").c_str()   : "--",
      g_dhtOK   ? (String(g_humid,0)+"%").c_str()  : "--",
      g_mq135OK ? (String((int)g_mq135Ppm)+"ppm").c_str() : "--",
      g_pmsOK   ? (String(g_pm25)+"ug").c_str()    : "--",
      g_gpsOK   ? (String(g_lat,4)+","+String(g_lng,4)).c_str() : "No fix"
    );

    if (g_alert) {
      Serial.println(F("  >>> CANH BAO: Vuot nguong an toan! <<<"));
    }
  }

  // Chuyển 4 trang mỗi 4 giây
  if (now - g_lastPage >= 4000) {
    g_lastPage = now;
    g_page = (g_page + 1) % 4;
  }

  switch (g_page) {
    case 0: drawPage0(); break;
    case 1: drawPage1(); break;
    case 2: drawPage2(); break;
    case 3: drawPage3(); break;
  }

  updateLED();
  delay(50);
}