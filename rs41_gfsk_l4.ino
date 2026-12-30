#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// RSM412 (STM32F100C8) pinout
#define SI4032_NSEL   PC13  // Chip select
#define SI4032_SCK    PB13  // SPI2 SCK
#define SI4032_MISO   PB14  // SPI2 SDO
#define SI4032_SDI    PB15  // SPI2 MOSI, direct TX data pin when SPI is off
#define POWER_OFF_PIN PA12  // LOW = stay on
#define GPS_RESET_PIN PA15  // HIGH = GPS active
#define VBAT_ADC_PIN  PA6   // RSM412 battery voltage divider (1:2)
#define LED_GREEN     PB7   // active LOW
#define LED_RED       PB8   // active LOW

#define SYMBOL_RATE            70000UL
#define PREAMBLE_BYTES         4096     // 0xAA before the frames
#define TAIL_BYTES             2048     // flushes the decoder
#define FRAME_COPIES           32       // same report repeated so the decoder can lock
#define TX_POWER               0x02     // +5 dBm
#define TX_PAUSE_MS            10000UL  // under 10 % duty cycle
#define GPS_POLL_EVERY_N_FIXED 5        // Once fixed, poll GPS every 5th packet (~90 s)
#define TEMP_OFFSET            1.0f     // +1.0 C calibration offset

// HardwareSerial on USART1: RX = PA10, TX = PA9
HardwareSerial gpsSerial(PA10, PA9);

struct GpsData {
  bool fix;           // true when valid position fix (GGA quality > 0)
  bool lock;          // true when 3D lock achieved (GSA mode == 3 or >= 4 sats)
  int sats_vis;       // satellites in view (from GSV, fallback to GGA sats)
  int sats_used;      // satellites used in solution (from GGA)
  float lat;
  float lon;
  float alt;          // altitude in meters (from GGA)
  float hdop;         // horizontal dilution of precision (from GGA)
  float speed_kmh;    // ground speed in km/h (from RMC)
  float heading;      // course over ground in degrees (from RMC)
  float climb_ms;     // vertical speed in m/s
  bool has_prev_alt;
  float prev_alt;
  uint32_t prev_alt_ms;
  bool has_home;
  float home_lat;
  float home_lon;
};

GpsData gps = {false, false, 0, 0, 0.0f, 0.0f, 0.0f, 99.9f, 0.0f, 0.0f, 0.0f, false, 0.0f, 0, false, 0.0f, 0.0f};
bool gps_psm_active = false;

uint8_t si4032_read(uint8_t reg) {
  digitalWrite(SI4032_NSEL, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(SI4032_NSEL, HIGH);
  return val;
}

void si4032_write(uint8_t reg, uint8_t val) {
  digitalWrite(SI4032_NSEL, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(val);
  digitalWrite(SI4032_NSEL, HIGH);
}

void spi_setup() {
  SPI.setMOSI(SI4032_SDI);
  SPI.setMISO(SI4032_MISO);
  SPI.setSCLK(SI4032_SCK);
  SPI.begin();
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
}

bool si4032_init() {
  pinMode(SI4032_NSEL, OUTPUT);
  digitalWrite(SI4032_NSEL, HIGH);
  spi_setup();
  delay(50);

  if (si4032_read(0x00) != 0x08) return false;

  si4032_write(0x07, 0x80);  // software reset
  delay(20);
  si4032_read(0x03);         // clear interrupt flags
  si4032_read(0x04);

  si4032_write(0x08, 0x00);
  si4032_write(0x09, 0x00);

  si4032_write(0x0B, 0x12);
  si4032_write(0x0C, 0x15);
  si4032_write(0x0D, 0x00);

  // 434.500 MHz with a 26 MHz reference
  si4032_write(0x75, 0x61);
  si4032_write(0x76, 0x10);
  si4032_write(0x77, 0xD4);

  // 70 kbit/s (26 MHz compensated)
  si4032_write(0x6E, 0x14);
  si4032_write(0x6F, 0xAD);
  si4032_write(0x70, 0x0C);

  // Deviation +/-25 kHz (26 MHz compensated)
  si4032_write(0x72, 0x2E);

  // Direct asynchronous mode via SDI, FSK
  si4032_write(0x71, 0x12);

  si4032_write(0x6D, TX_POWER);
  return true;
}

float read_si4032_temp() {
  // Select internal temperature sensor (adcsel[2:0] = 000) and trigger conversion (adcstart = 1)
  si4032_write(0x0F, 0x80);
  delay(2);
  uint8_t adc = si4032_read(0x11);
  // Si4032 temp sensor: -64 C to +64 C range, 0.5 C/LSB (0x00 = -64 C)
  return (adc * 0.5f) - 64.0f;
}

// ---- NMEA Parser & GPS Power Management ----
static float nmea_to_deg(const char *val, char hemi) {
  if (!val || !*val) return 0.0f;
  float raw = strtof(val, NULL);
  int deg = (int)(raw / 100.0f);
  float mins = raw - (deg * 100.0f);
  float dec = deg + (mins / 60.0f);
  if (hemi == 'S' || hemi == 'W') dec = -dec;
  return dec;
}

static int split_nmea(char *line, char **fields, int max_fields) {
  int count = 0;
  char *p = line;
  fields[count++] = p;
  while (*p && count < max_fields) {
    if (*p == ',' || *p == '*') {
      *p = '\0';
      fields[count++] = p + 1;
    }
    p++;
  }
  return count;
}

void parse_nmea(char *line) {
  char *fields[20] = {0};
  int count = split_nmea(line, fields, 20);
  if (count < 4) return;

  if (strncmp(fields[0], "$GPGGA", 6) == 0 || strncmp(fields[0], "$GNGGA", 6) == 0) {
    if (count < 10) return;
    int fix_q = atoi(fields[6]);
    gps.sats_used = atoi(fields[7]);
    if (gps.sats_vis < gps.sats_used) gps.sats_vis = gps.sats_used;
    if (*fields[8]) gps.hdop = strtof(fields[8], NULL);

    if (fix_q > 0 && *fields[2] && *fields[4]) {
      gps.fix = true;
      gps.lat = nmea_to_deg(fields[2], fields[3][0]);
      gps.lon = nmea_to_deg(fields[4], fields[5][0]);
      float new_alt = strtof(fields[9], NULL);
      uint32_t now_ms = millis();

      if (gps.has_prev_alt && (now_ms > gps.prev_alt_ms)) {
        float dt = (now_ms - gps.prev_alt_ms) / 1000.0f;
        gps.climb_ms = (new_alt - gps.prev_alt) / dt;
      }
      gps.alt = new_alt;
      gps.prev_alt = new_alt;
      gps.prev_alt_ms = now_ms;
      gps.has_prev_alt = true;

      if (gps.sats_used >= 4) gps.lock = true;
      if (gps.lock && !gps.has_home) {
        gps.home_lat = gps.lat;
        gps.home_lon = gps.lon;
        gps.has_home = true;
      }
    } else {
      gps.fix = false;
      gps.lock = false;
    }
  } else if (strncmp(fields[0], "$GPRMC", 6) == 0 || strncmp(fields[0], "$GNRMC", 6) == 0) {
    if (count >= 9 && fields[2][0] == 'A') {
      if (*fields[7]) gps.speed_kmh = strtof(fields[7], NULL) * 1.852f;
      if (*fields[8]) gps.heading   = strtof(fields[8], NULL);
    }
  } else if (strncmp(fields[0], "$GPGSA", 6) == 0 || strncmp(fields[0], "$GNGSA", 6) == 0) {
    int mode = atoi(fields[2]);
    gps.lock = (mode >= 3);
    if (gps.lock && gps.fix && !gps.has_home) {
      gps.home_lat = gps.lat;
      gps.home_lon = gps.lon;
      gps.has_home = true;
    }
  } else if (strncmp(fields[0], "$GPGSV", 6) == 0 || strncmp(fields[0], "$GNGSV", 6) == 0) {
    int vis = atoi(fields[3]);
    if (vis > 0) gps.sats_vis = vis;
  }
}

void update_gps(uint32_t listen_ms) {
  while (gpsSerial.available()) gpsSerial.read();

  char buf[100];
  uint8_t idx = 0;
  uint32_t start = millis();
  bool got_gga = false;
  bool got_rmc = false;

  while (millis() - start < listen_ms) {
    while (gpsSerial.available()) {
      char c = gpsSerial.read();
      if (c == '$') {
        idx = 0;
        buf[idx++] = c;
      } else if (c == '\r' || c == '\n') {
        if (idx > 6) {
          buf[idx] = '\0';
          if (strncmp(buf, "$GPGGA", 6) == 0 || strncmp(buf, "$GNGGA", 6) == 0) got_gga = true;
          if (strncmp(buf, "$GPRMC", 6) == 0 || strncmp(buf, "$GNRMC", 6) == 0) got_rmc = true;
          parse_nmea(buf);
        }
        idx = 0;
      } else if (idx < sizeof(buf) - 1) {
        buf[idx++] = c;
      }
    }
    if (got_gga && got_rmc && gps.lock) break;
  }
}

void set_gps_power_save(bool enable) {
  if (enable == gps_psm_active) return;
  if (enable) {
    const uint8_t ubx_psm[] = {0xB5, 0x62, 0x06, 0x11, 0x02, 0x00, 0x08, 0x01, 0x22, 0x92};
    gpsSerial.write(ubx_psm, sizeof(ubx_psm));
  } else {
    const uint8_t ubx_cont[] = {0xB5, 0x62, 0x06, 0x11, 0x02, 0x00, 0x08, 0x00, 0x21, 0x91};
    gpsSerial.write(ubx_cont, sizeof(ubx_cont));
  }
  gps_psm_active = enable;
}

void low_power_pause(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    __WFI();
  }
}

// ---- Great-Circle Distance (km) & Initial Bearing (deg) ----
void calc_distance_bearing(float lat1, float lon1, float lat2, float lon2, float *dist_km, float *bearing_deg) {
  const float DEG2RAD = 0.0174532925f;
  const float RAD2DEG = 57.2957795f;
  const float R_EARTH = 6371.0f;

  float p1 = lat1 * DEG2RAD;
  float p2 = lat2 * DEG2RAD;
  float dp = (lat2 - lat1) * DEG2RAD;
  float dl = (lon2 - lon1) * DEG2RAD;

  float a = sinf(dp * 0.5f) * sinf(dp * 0.5f) +
            cosf(p1) * cosf(p2) * sinf(dl * 0.5f) * sinf(dl * 0.5f);
  float c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
  *dist_km = R_EARTH * c;

  float y = sinf(dl) * cosf(p2);
  float x = cosf(p1) * sinf(p2) - sinf(p1) * cosf(p2) * cosf(dl);
  float brng = atan2f(y, x) * RAD2DEG;
  if (brng < 0.0f) brng += 360.0f;
  *bearing_deg = brng;
}

// ---- ENCODER START ----
static uint8_t frame[1024];        // ASM + 892 data + 128 RS parity
static uint8_t alpha_to[256], index_of[256], genpoly[33];
static uint8_t to_dual[256], from_dual[256], conv_lut[128], rnd[255];

static inline int mod255(int x) { return x % 255; }

void encoder_setup() {
  int sr = 1;
  index_of[0] = 255;
  alpha_to[255] = 0;
  for (int i = 0; i < 255; i++) {
    index_of[sr] = i;
    alpha_to[i] = sr;
    sr <<= 1;
    if (sr & 0x100) sr ^= 0x187;
  }

  genpoly[0] = 1;
  for (int i = 0, root = 112 * 11; i < 32; i++, root += 11) {
    genpoly[i + 1] = 1;
    for (int j = i; j > 0; j--)
      genpoly[j] = genpoly[j] ? genpoly[j - 1] ^ alpha_to[mod255(index_of[genpoly[j]] + root)]
                              : genpoly[j - 1];
    genpoly[0] = alpha_to[mod255(index_of[genpoly[0]] + root)];
  }
  for (int i = 0; i <= 32; i++) genpoly[i] = index_of[genpoly[i]];

  static const uint8_t tal[8] = {0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b};
  for (int i = 0; i < 256; i++) {
    uint8_t v = 0;
    for (int k = 0; k < 8; k++)
      if (i & (1 << k)) v ^= tal[7 - k];
    to_dual[i] = v;
    from_dual[v] = i;
  }

  uint8_t st = 0xFF;
  for (int i = 0; i < 255; i++) {
    uint8_t out = 0;
    for (int b = 0; b < 8; b++) {
      out = (out << 1) | (st >> 7);
uint8_t fb = (st ^ (st >> 2) ^ (st >> 4) ^ (st >> 7)) & 1;
st = (st << 1) | fb;
}
rnd[i] = out;
}
for (int i = 0; i < 128; i++)
conv_lut[i] = (__builtin_parity(i & 79) << 1) | __builtin_parity(i & 109);
}
static uint32_t crc32_calc(const uint8_t *p, int n) {
uint32_t c = 0xFFFFFFFF;
while (n--) {
c ^= *p++;
for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320 & -(c & 1));
}
return ~c;
}
static void put_be32(uint8_t *p, uint32_t v) {
p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
}
void build_frame(uint8_t file_id, const char *text) {
int len = strlen(text);
if (len > 840) len = 840;
uint8_t *d = frame + 4;
frame[0] = 0x1A; frame[1] = 0xCF; frame[2] = 0xFC; frame[3] = 0x1D;
memcpy(d, "FILE", 4);
d[4] = file_id;
d[5] = 0; d[6] = 0;
d[7] = 0; d[8] = 1;
uint8_t *f = d + 9;
memset(f, ' ', 883);
memset(f, 0, 32);
memcpy(f, "tlm.txt", 7);
put_be32(f + 32, len);
put_be32(f + 36, crc32_calc((const uint8_t *)text, len));
memcpy(f + 40, text, len);
for (int c = 0; c < 4; c++) {
uint8_t par[32] = {0};
for (int i = 0; i < 223; i++) {
uint8_t fb = index_of[from_dual[d[i * 4 + c]] ^ par[0]];
if (fb != 255)
for (int j = 1; j < 32; j++) par[j] ^= alpha_to[mod255(fb + genpoly[32 - j])];
memmove(par, par + 1, 31);
par[31] = (fb != 255) ? alpha_to[mod255(fb + genpoly[0])] : 0;
}
for (int i = 0; i < 32; i++) d[892 + i * 4 + c] = to_dual[par[i]];
}
for (int i = 0; i < 1020; i++) d[i] ^= rnd[i % 255];
}
// ---- ENCODER END ----
void timer_setup() {
__HAL_RCC_TIM2_CLK_ENABLE();
TIM2->CR1 = 0;
TIM2->CCER = 0;
TIM2->CCMR1 = 0;
TIM2->PSC = 0;
TIM2->ARR = (SystemCoreClock + SYMBOL_RATE / 2) / SYMBOL_RATE - 1;
TIM2->EGR = TIM_EGR_UG;
TIM2->SR  = 0;
}
static inline void send_symbol(uint32_t one) {
uint32_t out = one ? GPIO_BSRR_BS15 : GPIO_BSRR_BR15;
while (!(TIM2->SR & TIM_SR_UIF)) {}
TIM2->SR = ~TIM_SR_UIF;
GPIOB->BSRR = out;
}
static void send_fill(int n) {
while (n--)
for (int i = 7; i >= 0; i--) send_symbol((0xAA >> i) & 1);
}
static void send_frames() {
uint8_t diff = 0, sr = 0;
for (int copy = 0; copy < FRAME_COPIES; copy++)
for (int n = 0; n < 1024; n++)
for (int i = 7; i >= 0; i--) {
diff ^= (frame[n] >> i) & 1;
sr = ((sr << 1) | diff) & 0x7F;
uint8_t pair = conv_lut[sr];
send_symbol(pair & 2);
send_symbol(pair & 1);
}
}
void transmit() {
timer_setup();
si4032_read(0x03);
si4032_read(0x04);
si4032_write(0x07, 0x09);
delay(2);
SPI.end();
pinMode(SI4032_SDI, OUTPUT);
digitalWrite(SI4032_SDI, LOW);
digitalWrite(LED_GREEN, LOW);
noInterrupts();
TIM2->CNT = 0;
TIM2->SR  = 0;
TIM2->CR1 = TIM_CR1_CEN;
send_fill(PREAMBLE_BYTES);
send_frames();
send_fill(TAIL_BYTES);
while (!(TIM2->SR & TIM_SR_UIF)) {}
TIM2->CR1 = 0;
interrupts();
digitalWrite(SI4032_SDI, LOW);
digitalWrite(LED_GREEN, HIGH);
spi_setup();
si4032_write(0x07, 0x01);
}
// ---- Sensor boom (RSM412) ----
#define PULLUP_TM  PB12
#define PULLUP_HYG PA2
#define SW_R750    PB6
#define SW_R1100   PA3
#define SW_TEMP    PC15
#define SW_HUM     PB3
#define SW_C47     PB4
#define SW_C0      PB5
#define SW_HEATT   PC14
#define MEAS_IN    PA1
#define HEAT_HUM1  PA7
#define HEAT_HUM2  PB9
#define TEMP_SCALE 1.0f
#define CAP_DRY    44.45f
#define CAP_SPAN   10.0f
static const uint32_t boom_pins[] = {PULLUP_TM, PULLUP_HYG, SW_R750, SW_R1100, SW_TEMP,
SW_HUM, SW_C47, SW_C0, SW_HEATT, HEAT_HUM1, HEAT_HUM2};
void boom_off() {
for (uint32_t pin : boom_pins) digitalWrite(pin, LOW);
}
void boom_setup() {
__HAL_RCC_AFIO_CLK_ENABLE();
__HAL_AFIO_REMAP_SWJ_NOJTAG();
for (uint32_t pin : boom_pins) pinMode(pin, OUTPUT);
pinMode(MEAS_IN, INPUT);
boom_off();
}
static bool wait_edge() {
for (uint32_t guard = 20000; guard; guard--)
if (TIM2->SR & TIM_SR_CC2IF) return true;
return false;
}
float measure_period(uint32_t sw, uint32_t supply) {
const int N = 2000;
boom_off();
digitalWrite(supply, HIGH);
digitalWrite(sw, HIGH);
delay(20);
__HAL_RCC_TIM2_CLK_ENABLE();
TIM2->CR1 = 0;
TIM2->PSC = 0;
TIM2->ARR = 0xFFFF;
TIM2->CCMR1 = TIM_CCMR1_CC2S_0;
TIM2->CCER = TIM_CCER_CC2E;
TIM2->EGR = TIM_EGR_UG;
TIM2->CR1 = TIM_CR1_CEN;
uint32_t total = 0;
noInterrupts();
TIM2->SR = 0;
bool ok = wait_edge();
uint16_t prev = TIM2->CCR2;
for (int i = 0; ok && i < N; i++) {
ok = wait_edge();
uint16_t now = TIM2->CCR2;
total += (uint16_t)(now - prev);
prev = now;
}
interrupts();
TIM2->CR1 = 0;
boom_off();
return ok ? (float)total / N : 0;
}
static float between(float p, float p_lo, float p_hi, float lo, float hi) {
if (p <= 0 || p_lo <= 0 || p_hi <= 0 || p_lo == p_hi) return NAN;
return lo + (hi - lo) * (p - p_lo) / (p_hi - p_lo);
}
float resistance_to_temp(float r) {
if (isnan(r)) return NAN;
const float A = 3.9083e-3f, B = -5.775e-7f;
float disc = A * A - 4.0f * B * (1.0f - r * TEMP_SCALE / 1000.0f);
if (disc < 0.0f) return NAN;
float t = (-A + sqrtf(disc)) / (2.0f * B);
if (!(t > -100.0f && t < 100.0f)) return NAN;
return t + TEMP_OFFSET;
}
float calc_dew_point(float t, float rh) {
if (isnan(t) || isnan(rh) || rh <= 0.0f) return NAN;
const float a = 17.625f;
const float b = 243.04f;
float gamma = logf(rh / 100.0f) + (a * t) / (b + t);
return (b * gamma) / (a - gamma);
}
// Read internal VREFINT (1.20V), MCU core temp, and battery voltage
void read_system_health(float *vbat_out, float *vdd_out, float *mcu_temp_out) {
uint32_t sum_vref = 0, sum_temp = 0, sum_pa6 = 0, sum_pa5 = 0;
for (int i = 0; i < 8; i++) {
sum_vref += analogRead(AVREF);
sum_temp += analogRead(ATEMP);
sum_pa6  += analogRead(PA6);
sum_pa5  += analogRead(PA5);
delay(1);
}
float avg_vref = sum_vref / 8.0f;
float avg_temp = sum_temp / 8.0f;
float avg_bat  = (sum_pa6 > sum_pa5 ? sum_pa6 : sum_pa5) / 8.0f;
float vdd    = (avg_vref > 100.0f) ? (1.20f * 4095.0f / avg_vref) : 3.30f;
float vsense = (avg_temp / 4095.0f) * vdd;
float mcu_t  = ((1.43f - vsense) / 0.0043f) + 25.0f;
float vbat   = (avg_bat / 4095.0f) * vdd * 2.0f;
*vdd_out      = vdd;
*mcu_temp_out = mcu_t;
*vbat_out     = vbat;
}
void format_x10(char *out, int size, float v) {
if (isnan(v)) { snprintf(out, size, "n/a"); return; }
long x = lroundf(v * 10);
snprintf(out, size, "%s%ld.%ld", x < 0 ? "-" : "", labs(x) / 10, labs(x) % 10);
}
void format_x100(char *out, int size, float v) {
if (isnan(v)) { snprintf(out, size, "n/a"); return; }
long x = lroundf(v * 100);
snprintf(out, size, "%s%ld.%02ld", x < 0 ? "-" : "", labs(x) / 100, labs(x) % 100);
}
void format_coord(char *out, int size, float v, bool valid) {
if (!valid) { snprintf(out, size, "n/a"); return; }
long x = lroundf(v * 100000L);
snprintf(out, size, "%s%ld.%05ld", x < 0 ? "-" : "", labs(x) / 100000L, labs(x) % 100000L);
}
void setup() {
pinMode(POWER_OFF_PIN, OUTPUT);
digitalWrite(POWER_OFF_PIN, LOW);
// Keep SWD debug clock alive during __WFI() sleep on STM32F100
DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP;
analogReadResolution(12);
boom_setup();
pinMode(GPS_RESET_PIN, OUTPUT);
digitalWrite(GPS_RESET_PIN, HIGH);
gpsSerial.begin(9600);
pinMode(LED_GREEN, OUTPUT);
pinMode(LED_RED, OUTPUT);
digitalWrite(LED_GREEN, HIGH);
digitalWrite(LED_RED, HIGH);
if (!si4032_init()) {
while (true) {
digitalToggle(LED_RED);
delay(200);
}
}
timer_setup();
encoder_setup();
delay(500);
}
void loop() {
static uint32_t count = 0;
static uint8_t skip_counter = 0;
char text[512];
char ts[12], dps[12], hs[12], rs[12], cs[12];
char lats[16], lons[16], alts[12], spds[12], hdgs[12], hdops[12], clms[12], dsts[12], brgs[12];
char vs[12], vdds[12], mcuts[12], rts[12];
// Poll every cycle until fix; once fixed, poll every GPS_POLL_EVERY_N_FIXED cycles
if (!gps.fix || skip_counter == 0) {
update_gps(gps.fix ? 900 : 1200);
set_gps_power_save(gps.lock);
skip_counter = gps.fix ? (GPS_POLL_EVERY_N_FIXED - 1) : 0;
} else {
skip_counter--;
}
float p750  = measure_period(SW_R750,  PULLUP_TM);
float p1100 = measure_period(SW_R1100, PULLUP_TM);
float ptemp = measure_period(SW_TEMP,  PULLUP_TM);
float phum  = measure_period(SW_HUM,   PULLUP_HYG);
float pc47  = measure_period(SW_C47,   PULLUP_HYG);
float pc0   = measure_period(SW_C0,    PULLUP_HYG);
float r   = between(ptemp, p750, p1100, 750.0f, 1100.0f);
float cap = between(phum, pc0, pc47, 0.0f, 47.0f);
float t = resistance_to_temp(r);
float h = (cap - CAP_DRY) / CAP_SPAN * 100.0f;
if (!isnan(h)) h = constrain(h, 0.0f, 100.0f);
if (!(cap > 20 && cap < 150)) h = NAN;
float dew_pt = calc_dew_point(t, h);
float vbat = 0.0f, vdd = 3.30f, mcu_t = 0.0f;
read_system_health(&vbat, &vdd, &mcu_t);
// Read Si4032 internal radio chip temperature while SPI is active
float radio_t = read_si4032_temp();
float dist_km = NAN, bearing_deg = NAN;
if (gps.fix && gps.has_home) {
calc_distance_bearing(gps.home_lat, gps.home_lon, gps.lat, gps.lon, &dist_km, &bearing_deg);
}
bool is_it_cold = (!isnan(t) && t < 13.0f);
bool is_it_rain = (!isnan(h) && h > 80.0f);
format_x10(ts, sizeof(ts), t);
format_x10(dps, sizeof(dps), dew_pt);
format_x10(hs, sizeof(hs), h);
format_x10(rs, sizeof(rs), r);
format_x10(cs, sizeof(cs), cap);
format_coord(lats, sizeof(lats), gps.lat, gps.fix);
format_coord(lons, sizeof(lons), gps.lon, gps.fix);
format_x10(alts, sizeof(alts), gps.fix ? gps.alt : NAN);
format_x10(spds, sizeof(spds), gps.fix ? gps.speed_kmh : NAN);
format_x10(hdgs, sizeof(hdgs), gps.fix ? gps.heading : NAN);
format_x10(hdops, sizeof(hdops), gps.fix ? gps.hdop : NAN);
format_x10(clms, sizeof(clms), (gps.fix && gps.has_prev_alt) ? gps.climb_ms : NAN);
format_x100(dsts, sizeof(dsts), dist_km);
format_x10(brgs, sizeof(brgs), bearing_deg);
format_x100(vs, sizeof(vs), vbat);
format_x100(vdds, sizeof(vdds), vdd);
format_x10(mcuts, sizeof(mcuts), mcu_t);
format_x10(rts, sizeof(rts), radio_t);
snprintf(text, sizeof(text),
"temp: %s C\n"
"dew_point: %s C\n"
"humidity: %s %%\n"
"r_temp: %s ohm\n"
"cap_hum: %s pF\n"
"count: %lu\n"
"gps_fix: %s\n"
"gps_lock: %s\n"
"sats_vis: %d\n"
"hdop: %s\n"
"lat: %s\n"
"lon: %s\n"
"alt: %s m\n"
"speed: %s km/h\n"
"heading: %s deg\n"
"climb: %s m/s\n"
"dist: %s km\n"
"bearing: %s deg\n"
"is_it_cold: %s\n"
"is_it_rain: %s\n"
"voltage: %s V\n"
"vdd_3v3: %s V\n"
"mcu_temp: %s C\n"
"radio_temp: %s C\n",
ts, dps, hs, rs, cs, (unsigned long)(count + 1),
gps.fix ? "true" : "false",
gps.lock ? "true" : "false",
gps.sats_vis,
hdops,
lats, lons, alts, spds, hdgs, clms, dsts, brgs,
is_it_cold ? "true" : "false",
is_it_rain ? "true" : "false",
vs, vdds, mcuts, rts);
build_frame(count % 250 + 1, text);
count++;
transmit();
low_power_pause(TX_PAUSE_MS);
}