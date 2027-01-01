#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#if __has_include("spacecraft_image.h")
  #include "spacecraft_image.h"
#else
  #define FLASH_JPEG_CADU_COUNT 0UL
  const uint8_t flash_jpeg_cadus[1][1024] PROGMEM = {{0}};
#endif

struct TelemetrySnapshot;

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

// Spacecraft Identity & Dual-Frequency Downlink Configuration
#define SPACECRAFT_CALLSIGN     "PIZZASAT" // Up to 8 ASCII characters
#define FREQ_TLM_MHZ            434.500f   // Primary TT&C Telemetry Frequency (VCID 0)
#define FREQ_IMG_MHZ            434.800f   // Secondary Payload Image Frequency (VCID 1)
#define IMG_EVERY_N_CYCLES      2          // Transmit image on 434.800 MHz every 2nd cycle

#define SYMBOL_RATE             70000UL
#define PREAMBLE_BYTES          1024       // ~117 ms sync preamble
#define TAIL_BYTES              256        // ~29.3 ms Viterbi flush
#define SYNC_FRAMES_BEFORE_DATA 6          // 6 valid CCSDS Idle CADUs to lock Viterbi + Deframer
#define TLM_REPEATS             6          // 6 copies of VCID 0 on 434.500 MHz
#define IMG_PASS_REPEATS        2          // 2 passes of VCID 1 JPEG on 434.800 MHz
#define TX_POWER                0x03       // +8 dBm
#define TX_PAUSE_MS             10000UL    // 10 s pause between cycles
#define GPS_POLL_EVERY_N_FIXED  5          // Once fixed, poll GPS every 5th cycle
#define TEMP_OFFSET             1.0f       // +1.0 C calibration offset

// CCSDS Identifiers
#define CCSDS_SCID              0x02A
#define VCID_TLM                0
#define VCID_IMG                1
#define VCID_SYNC_IDLE          7
#define APID_HOUSEKEEPING       0x010
#define APID_SCIENCE_NAV        0x020
#define APID_IDLE               0x7FF

#define CADU_LEN                1024
#define LUT_256                 256
#define POLY_LEN                33
#define RND_LEN                 255

enum ResetCause : uint8_t {
  RST_UNKNOWN   = 0x00,
  RST_POWER_ON  = 0x01,
  RST_PIN       = 0x02,
  RST_SOFTWARE  = 0x04,
  RST_WATCHDOG  = 0x08,
  RST_LOW_POWER = 0x10
};

uint16_t boot_count = 0;
uint8_t  last_reset_cause = RST_UNKNOWN;

HardwareSerial gpsSerial(PA10, PA9);

struct GpsData {
  bool fix;
  bool lock;
  int sats_vis;
  int sats_used;
  float lat;
  float lon;
  float alt;
  float hdop;
  float speed_kmh;
  float heading;
  float climb_ms;
  bool has_prev_alt;
  float prev_alt;
  uint32_t prev_alt_ms;
  bool has_home;
  float home_lat;
  float home_lon;
};

struct TelemetrySnapshot {
  uint32_t pkt_count;
  uint32_t uptime_s;
  uint16_t boot_cnt;
  uint8_t  rst_cause;
  uint8_t  flags;
  float    vbat;
  float    vdd;
  float    mcu_t;
  float    radio_t;
  float    temp;
  float    dew_pt;
  float    humidity;
  float    r_temp;
  float    cap_hum;
  bool     gps_fix;
  float    lat;
  float    lon;
  float    alt;
  float    speed_kmh;
  float    heading;
  float    climb_ms;
  float    dist_km;
  float    bearing;
  float    hdop;
  uint8_t  sats_vis;
};

GpsData gps = {false, false, 0, 0, 0.0f, 0.0f, 0.0f, 99.9f, 0.0f, 0.0f, 0.0f, false, 0.0f, 0, false, 0.0f, 0.0f};
bool gps_psm_active = false;

void init_spacecraft_diagnostics() {
  uint32_t csr = RCC->CSR;
  uint8_t cause = 0;
  if (csr & RCC_CSR_PORRSTF)  cause |= RST_POWER_ON;
  if (csr & RCC_CSR_PINRSTF)  cause |= RST_PIN;
  if (csr & RCC_CSR_SFTRSTF)  cause |= RST_SOFTWARE;
  if (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) cause |= RST_WATCHDOG;
  if (csr & RCC_CSR_LPWRRSTF) cause |= RST_LOW_POWER;
  last_reset_cause = (cause == 0) ? RST_UNKNOWN : cause;

  RCC->CSR |= RCC_CSR_RMVF;
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_RCC_BKP_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();

  if (BKP->DR2 != 0xA55A) {
    BKP->DR2 = 0xA55A;
    BKP->DR1 = 1;
  } else {
    BKP->DR1 = (BKP->DR1 + 1) & 0xFFFF;
  }
  boot_count = (uint16_t)BKP->DR1;
}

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

void si4032_set_freq(float freq_mhz) {
  float offset_from_base = freq_mhz - 416.0f;
  uint8_t fb = (uint8_t)(offset_from_base / 17.3333333f);
  float rem = offset_from_base - (fb * 17.3333333f);
  uint16_t fc = (uint16_t)lroundf((rem / 17.3333333f) * 64000.0f);
  si4032_write(0x75, 0x60 | (fb & 0x1F));
  si4032_write(0x76, (fc >> 8) & 0xFF);
  si4032_write(0x77, fc & 0xFF);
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

  si4032_write(0x07, 0x80);
  delay(20);
  si4032_read(0x03);
  si4032_read(0x04);

  si4032_write(0x08, 0x00);
  si4032_write(0x09, 0x00);
  si4032_write(0x0B, 0x12);
  si4032_write(0x0C, 0x15);
  si4032_write(0x0D, 0x00);

  si4032_set_freq(FREQ_TLM_MHZ);

  si4032_write(0x6E, 0x14);
  si4032_write(0x6F, 0xAD);
  si4032_write(0x70, 0x0C);
  si4032_write(0x72, 0x2E);
  si4032_write(0x71, 0x12);
  si4032_write(0x6D, TX_POWER);
  return true;
}

float read_si4032_temp() {
  si4032_write(0x0F, 0x80);
  delay(2);
  uint8_t adc = si4032_read(0x11);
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
  *(fields + count++) = p;
  while (*p && count < max_fields) {
    if (*p == ',' || *p == '*') {
      *p = '\0';
      *(fields + count++) = p + 1;
    }
    p++;
  }
  return count;
}

void parse_nmea(char *line) {
  const int MAX_F = 20;
  char *fields[MAX_F] = {0};
  int count = split_nmea(line, fields, MAX_F);
  if (count < 4) return;

  char *f0 = *(fields + 0);
  if (strncmp(f0, "$GPGGA", 6) == 0 || strncmp(f0, "$GNGGA", 6) == 0) {
    if (count < 10) return;
    int fix_q = atoi(*(fields + 6));
    gps.sats_used = atoi(*(fields + 7));
    if (gps.sats_vis < gps.sats_used) gps.sats_vis = gps.sats_used;
    if (**(fields + 8)) gps.hdop = strtof(*(fields + 8), NULL);

    if (fix_q > 0 && **(fields + 2) && **(fields + 4)) {
      gps.fix = true;
      gps.lat = nmea_to_deg(*(fields + 2), **(fields + 3));
      gps.lon = nmea_to_deg(*(fields + 4), **(fields + 5));
      float new_alt = strtof(*(fields + 9), NULL);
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
  } else if (strncmp(f0, "$GPRMC", 6) == 0 || strncmp(f0, "$GNRMC", 6) == 0) {
    if (count >= 9 && **(fields + 2) == 'A') {
      if (**(fields + 7)) gps.speed_kmh = strtof(*(fields + 7), NULL) * 1.852f;
      if (**(fields + 8)) gps.heading   = strtof(*(fields + 8), NULL);
    }
  } else if (strncmp(f0, "$GPGSA", 6) == 0 || strncmp(f0, "$GNGSA", 6) == 0) {
    int mode = atoi(*(fields + 2));
    gps.lock = (mode >= 3);
    if (gps.lock && gps.fix && !gps.has_home) {
      gps.home_lat = gps.lat;
      gps.home_lon = gps.lon;
      gps.has_home = true;
    }
  } else if (strncmp(f0, "$GPGSV", 6) == 0 || strncmp(f0, "$GNGSV", 6) == 0) {
    int vis = atoi(*(fields + 3));
    if (vis > 0) gps.sats_vis = vis;
  }
}

void update_gps(uint32_t listen_ms) {
  while (gpsSerial.available()) gpsSerial.read();

  const uint8_t BUF_LEN = 100;
  char buf[BUF_LEN];
  uint8_t idx = 0;
  uint32_t start = millis();
  bool got_gga = false;
  bool got_rmc = false;

  while (millis() - start < listen_ms) {
    while (gpsSerial.available()) {
      char c = gpsSerial.read();
      if (c == '$') {
        idx = 0;
        *(buf + idx++) = c;
      } else if (c == '\r' || c == '\n') {
        if (idx > 6) {
          *(buf + idx) = '\0';
          if (strncmp(buf, "$GPGGA", 6) == 0 || strncmp(buf, "$GNGGA", 6) == 0) got_gga = true;
          if (strncmp(buf, "$GPRMC", 6) == 0 || strncmp(buf, "$GNRMC", 6) == 0) got_rmc = true;
          parse_nmea(buf);
        }
        idx = 0;
      } else if (idx < BUF_LEN - 1) {
        *(buf + idx++) = c;
      }
    }
    if (got_gga && got_rmc && gps.lock) break;
  }
}

void set_gps_power_save(bool enable) {
  if (enable == gps_psm_active) return;
  if (enable) {
    const uint8_t ubx_psm[10] = {0xB5, 0x62, 0x06, 0x11, 0x02, 0x00, 0x08, 0x01, 0x22, 0x92};
    gpsSerial.write(ubx_psm, sizeof(ubx_psm));
  } else {
    const uint8_t ubx_cont[10] = {0xB5, 0x62, 0x06, 0x11, 0x02, 0x00, 0x08, 0x00, 0x21, 0x91};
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
// ---- DUAL-BUFFER CCSDS ENCODER (VCID 7 Sync + VCID 0 TLM + Flash Pre-Encoded VCID 1 JPEG) ----
static uint8_t cadu_buf_a[CADU_LEN];  // VCID 7 sync frame
static uint8_t cadu_buf_b[CADU_LEN];  // VCID 0 telemetry frame
static uint8_t alpha_to[LUT_256], index_of[LUT_256], genpoly[POLY_LEN];
static uint8_t to_dual[LUT_256], from_dual[LUT_256], rnd[RND_LEN];
static uint8_t  mcfc    = 0;
static uint8_t  vcfc_0  = 0;
static uint16_t seq_hk  = 0;
static uint16_t seq_sci = 0;
static uint16_t seq_idl = 0;
static inline int mod255(int x) { return x % 255; }
static inline uint8_t get_alpha(int idx) { return *(alpha_to + idx); }
static inline uint8_t get_index(int val) { return *(index_of + val); }
static inline uint8_t get_from_dual(uint8_t val) { return *(from_dual + val); }
void encoder_setup() {
int sr = 1;
*index_of = 255;
*alpha_to = 0;
for (int i = 0; i < 255; i++) {
*(index_of + sr) = i;
*(alpha_to + i) = sr;
sr <<= 1;
if (sr & 0x100) sr ^= 0x187;
}
*genpoly = 1;
for (int i = 0, root = 112 * 11; i < 32; i++, root += 11) {
*(genpoly + i + 1) = 1;
for (int j = i; j > 0; j--) {
uint8_t gj = *(genpoly + j);
*(genpoly + j) = gj ? *(genpoly + j - 1) ^ get_alpha(mod255(get_index(gj) + root))
: *(genpoly + j - 1);
}
*genpoly = get_alpha(mod255(get_index(*genpoly) + root));
}
for (int i = 0; i <= 32; i++) *(genpoly + i) = get_index(*(genpoly + i));
const int TAL_LEN = 8;
static const uint8_t tal[TAL_LEN] = {0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b};
for (int i = 0; i < 256; i++) {
uint8_t v = 0;
for (int k = 0; k < 8; k++)
if (i & (1 << k)) v ^= *(tal + 7 - k);
*(to_dual + i) = v;
*(from_dual + v) = i;
}
uint8_t st = 0xFF;
for (int i = 0; i < 255; i++) {
uint8_t out = 0;
for (int b = 0; b < 8; b++) {
out = (out << 1) | (st >> 7);
uint8_t fb = (st ^ (st >> 2) ^ (st >> 4) ^ (st >> 7)) & 1;
st = (st << 1) | fb;
}
*(rnd + i) = out;
}
}
static inline void put_be16(uint8_t *p, uint16_t v) {
*(p + 0) = v >> 8;
*(p + 1) = v & 0xFF;
}
static inline void put_be32(uint8_t *p, uint32_t v) {
*(p + 0) = v >> 24;
*(p + 1) = v >> 16;
*(p + 2) = v >> 8;
*(p + 3) = v & 0xFF;
}
static uint16_t crc16_ccitt(const uint8_t *p, int n) {
uint16_t crc = 0xFFFF;
while (n--) {
crc ^= (uint16_t)(*p++) << 8;
for (int k = 0; k < 8; k++)
crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
}
return crc;
}
static int write_space_packet_header(uint8_t *buf, uint16_t apid, uint16_t seq_flags, uint16_t &seq_cnt, uint16_t data_len) {
put_be16(buf, apid & 0x07FF);
put_be16(buf + 2, (seq_flags & 0xC000) | (seq_cnt & 0x3FFF));
seq_cnt = (seq_cnt + 1) & 0x3FFF;
put_be16(buf + 4, data_len - 1);
return 6;
}
void finalize_cadu(uint8_t *cadu) {
*(cadu + 0) = 0x1A;
*(cadu + 1) = 0xCF;
*(cadu + 2) = 0xFC;
*(cadu + 3) = 0x1D;
uint8_t *tm = cadu + 4;
uint16_t fecf = crc16_ccitt(tm, 890);
put_be16(tm + 890, fecf);
const int PAR_LEN = 32;
for (int c = 0; c < 4; c++) {
uint8_t par[PAR_LEN] = {0};
for (int i = 0; i < 223; i++) {
uint8_t fb = get_index(get_from_dual(*(tm + i * 4 + c)) ^ *par);
if (fb != 255)
for (int j = 1; j < 32; j++) *(par + j) ^= get_alpha(mod255(fb + *(genpoly + 32 - j)));
memmove(par, par + 1, 31);
*(par + 31) = (fb != 255) ? get_alpha(mod255(fb + *genpoly)) : 0;
}
for (int i = 0; i < 32; i++) *(tm + 892 + i * 4 + c) = *(to_dual + *(par + i));
}
for (int i = 0; i < 1020; i++) *(tm + i) ^= *(rnd + (i % 255));
}
static inline int16_t pack_i16_x10(float v) {
if (isnan(v)) return (int16_t)0x8000;
long x = lroundf(v * 10.0f);
if (x < -32767) x = -32767;
if (x >  32767) x =  32767;
return (int16_t)x;
}
static inline uint16_t pack_u16_x10(float v) {
if (isnan(v) || v < 0.0f) return 0xFFFF;
long x = lroundf(v * 10.0f);
if (x > 65534) x = 65534;
return (uint16_t)x;
}
static inline uint16_t pack_u16_x100(float v) {
if (isnan(v) || v < 0.0f) return 0xFFFF;
long x = lroundf(v * 100.0f);
if (x > 65534) x = 65534;
return (uint16_t)x;
}
void build_vcid7_sync_into(uint8_t *cadu_dst) {
uint8_t *tm = cadu_dst + 4;
put_be16(tm, ((CCSDS_SCID & 0x03FF) << 4) | ((VCID_SYNC_IDLE & 0x07) << 1));
*(tm + 2) = mcfc++;
*(tm + 3) = 0;
put_be16(tm + 4, 0x1FFF);
uint8_t *df = tm + 6;
uint16_t idle_len = 884 - 6;
write_space_packet_header(df, APID_IDLE, 0xC000, seq_idl, idle_len);
memset(df + 6, 0x55, idle_len);
finalize_cadu(cadu_dst);
}
void build_vcid0_into(uint8_t *cadu_dst, const TelemetrySnapshot &tlm) {
uint8_t *tm0 = cadu_dst + 4;
put_be16(tm0, ((CCSDS_SCID & 0x03FF) << 4) | ((VCID_TLM & 0x07) << 1));
*(tm0 + 2) = mcfc++;
*(tm0 + 3) = vcfc_0++;
put_be16(tm0 + 4, 0x1800);
uint8_t *df0 = tm0 + 6;
int offset = 0;
offset += write_space_packet_header(df0 + offset, APID_HOUSEKEEPING, 0xC000, seq_hk, 30);
put_be32(df0 + offset, tlm.pkt_count);                         offset += 4;
put_be32(df0 + offset, tlm.uptime_s);                          offset += 4;
put_be16(df0 + offset, tlm.boot_cnt);                          offset += 2;
*(df0 + offset++) = tlm.rst_cause;
*(df0 + offset++) = tlm.flags;
put_be16(df0 + offset, (uint16_t)lroundf(tlm.vbat * 1000.0f)); offset += 2;
put_be16(df0 + offset, (uint16_t)lroundf(tlm.vdd  * 1000.0f)); offset += 2;
put_be16(df0 + offset, (uint16_t)pack_i16_x10(tlm.mcu_t));     offset += 2;
put_be16(df0 + offset, (uint16_t)pack_i16_x10(tlm.radio_t));   offset += 2;
memset(df0 + offset, 0, 8);
strncpy((char *)(df0 + offset), SPACECRAFT_CALLSIGN, 8);       offset += 8;
put_be16(df0 + offset, crc16_ccitt(df0, offset));              offset += 2;
int sci_start = offset;
offset += write_space_packet_header(df0 + offset, APID_SCIENCE_NAV, 0xC000, seq_sci, 36);
put_be16(df0 + offset, (uint16_t)pack_i16_x10(tlm.temp));      offset += 2;
put_be16(df0 + offset, (uint16_t)pack_i16_x10(tlm.dew_pt));    offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.humidity));            offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.r_temp));              offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.cap_hum));             offset += 2;
int32_t lat_e5 = tlm.gps_fix ? lroundf(tlm.lat * 100000.0f) : (int32_t)0x80000000L;
int32_t lon_e5 = tlm.gps_fix ? lroundf(tlm.lon * 100000.0f) : (int32_t)0x80000000L;
put_be32(df0 + offset, (uint32_t)lat_e5);                      offset += 4;
put_be32(df0 + offset, (uint32_t)lon_e5);                      offset += 4;
put_be16(df0 + offset, (uint16_t)pack_i16_x10(tlm.gps_fix ? tlm.alt : NAN));       offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.gps_fix ? tlm.speed_kmh : NAN));           offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.gps_fix ? tlm.heading : NAN));             offset += 2;
put_be16(df0 + offset, (uint16_t)pack_i16_x10(tlm.gps_fix ? tlm.climb_ms : NAN));  offset += 2;
put_be16(df0 + offset, pack_u16_x100(tlm.dist_km));                                offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.bearing));                                 offset += 2;
put_be16(df0 + offset, pack_u16_x10(tlm.gps_fix ? tlm.hdop : NAN));                offset += 2;
*(df0 + offset++) = tlm.sats_vis;
*(df0 + offset++) = 0x00;
put_be16(df0 + offset, crc16_ccitt(df0 + sci_start, offset - sci_start));
offset += 2;
int rem0 = 884 - offset;
if (rem0 >= 7) {
uint16_t idle_len = (uint16_t)(rem0 - 6);
offset += write_space_packet_header(df0 + offset, APID_IDLE, 0xC000, seq_idl, idle_len);
memset(df0 + offset, 0x55, idle_len);
}
finalize_cadu(cadu_dst);
}
// ---- DIRECT-POLLING TIM3 TRANSMITTER (Zero Jitter, 0.000 BER) ----
void timer_setup_capture() {
__HAL_RCC_TIM2_CLK_ENABLE();
TIM2->CR1 = 0;
TIM2->DIER = 0;
TIM2->CCER = 0;
TIM2->CCMR1 = 0;
TIM2->PSC = 0;
TIM2->ARR = 0xFFFF;
TIM2->EGR = TIM_EGR_UG;
TIM2->SR  = 0;
}
static inline void send_symbol_tim3(uint32_t one) {
uint32_t out = one ? GPIO_BSRR_BS15 : GPIO_BSRR_BR15;
while (!(TIM3->SR & TIM_SR_UIF)) {}
TIM3->SR = ~TIM_SR_UIF;
GPIOB->BSRR = out;
}
static void send_fill_tim3(int n) {
while (n--) {
for (int i = 7; i >= 0; i--) send_symbol_tim3((0xAA >> i) & 1);
}
}
static void send_cadu_tim3(const uint8_t *cadu, uint8_t &diff, uint8_t &sr) {
for (int n = 0; n < CADU_LEN; n++) {
uint8_t b = *(cadu + n);
for (int i = 7; i >= 0; i--) {
diff ^= (b >> i) & 1;
sr = ((sr << 1) | diff) & 0x7F;
uint8_t pair = (__builtin_parity(sr & 79) << 1) | __builtin_parity(sr & 109);
send_symbol_tim3(pair & 2);
send_symbol_tim3(pair & 1);
}
}
}
void transmit_channel_ping_pong(float freq_mhz, bool is_image, const TelemetrySnapshot &tlm) {
if (is_image && FLASH_JPEG_CADU_COUNT == 0) return;
build_vcid7_sync_into(cadu_buf_a);
if (!is_image) {
build_vcid0_into(cadu_buf_b, tlm);
}
si4032_set_freq(freq_mhz);
si4032_read(0x03);
si4032_read(0x04);
si4032_write(0x07, 0x09);
delay(2);
SPI.end();
pinMode(SI4032_SDI, OUTPUT);
digitalWrite(SI4032_SDI, LOW);
digitalWrite(LED_GREEN, LOW);
__HAL_RCC_TIM3_CLK_ENABLE();
TIM3->CR1   = 0;
TIM3->DIER  = 0;
TIM3->CCER  = 0;
TIM3->CCMR1 = 0;
TIM3->PSC   = 0;
TIM3->ARR   = (SystemCoreClock + SYMBOL_RATE / 2) / SYMBOL_RATE - 1;
TIM3->EGR   = TIM_EGR_UG;
TIM3->SR    = 0;
noInterrupts();
TIM3->CNT = 0;
TIM3->SR  = 0;
TIM3->CR1 = TIM_CR1_CEN;
send_fill_tim3(PREAMBLE_BYTES);
uint8_t diff = 0, sr = 0;
// 1. Send continuous VCID 7 sync frames so SatDump locks before data starts
for (int s = 0; s < SYNC_FRAMES_BEFORE_DATA; s++) {
send_cadu_tim3(cadu_buf_a, diff, sr);
}
if (!is_image) {
// 2A. Continuous VCID 0 Telemetry frames on 434.500 MHz
for (int r = 0; r < TLM_REPEATS; r++) {
send_cadu_tim3(cadu_buf_b, diff, sr);
}
} else {
// 2B. Continuous Pre-Encoded VCID 1 JPEG CADUs straight from Flash on 434.800 MHz
for (int pass = 0; pass < IMG_PASS_REPEATS; pass++) {
for (uint32_t seg = 0; seg < FLASH_JPEG_CADU_COUNT; seg++) {
send_cadu_tim3(*(flash_jpeg_cadus + seg), diff, sr);
}
}
}
send_fill_tim3(TAIL_BYTES);
while (!(TIM3->SR & TIM_SR_UIF)) {}
TIM3->CR1 = 0;
interrupts();
digitalWrite(SI4032_SDI, LOW);
digitalWrite(LED_GREEN, HIGH);
spi_setup();
si4032_write(0x07, 0x01);
}
// ---- ENCODER END ----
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
const int BOOM_PIN_CNT = 11;
static const uint32_t boom_pins[BOOM_PIN_CNT] = {
PULLUP_TM, PULLUP_HYG, SW_R750, SW_R1100, SW_TEMP,
SW_HUM, SW_C47, SW_C0, SW_HEATT, HEAT_HUM1, HEAT_HUM2
};
void boom_off() {
for (int i = 0; i < BOOM_PIN_CNT; i++) digitalWrite(*(boom_pins + i), LOW);
}
void boom_setup() {
__HAL_RCC_AFIO_CLK_ENABLE();
__HAL_AFIO_REMAP_SWJ_NOJTAG();
for (int i = 0; i < BOOM_PIN_CNT; i++) pinMode(*(boom_pins + i), OUTPUT);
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
timer_setup_capture();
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
void setup() {
pinMode(POWER_OFF_PIN, OUTPUT);
digitalWrite(POWER_OFF_PIN, LOW);
DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP;
init_spacecraft_diagnostics();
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
encoder_setup();
delay(500);
}
void loop() {
static uint32_t count = 0;
static uint8_t skip_counter = 0;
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
float t   = resistance_to_temp(r);
float h = (cap - CAP_DRY) / CAP_SPAN * 100.0f;
if (!isnan(h)) h = constrain(h, 0.0f, 100.0f);
if (!(cap > 20 && cap < 150)) h = NAN;
float dew_pt = calc_dew_point(t, h);
float vbat = 0.0f, vdd = 3.30f, mcu_t = 0.0f;
read_system_health(&vbat, &vdd, &mcu_t);
float radio_t = read_si4032_temp();
float dist_km = NAN, bearing_deg = NAN;
if (gps.fix && gps.has_home) {
calc_distance_bearing(gps.home_lat, gps.home_lon, gps.lat, gps.lon, &dist_km, &bearing_deg);
}
bool is_it_cold = (!isnan(t) && t < 13.0f);
bool is_it_rain = (!isnan(h) && h > 80.0f);
uint8_t flags = 0;
if (gps.fix)        flags |= (1 << 0);
if (gps.lock)       flags |= (1 << 1);
if (is_it_cold)     flags |= (1 << 2);
if (is_it_rain)     flags |= (1 << 3);
if (gps_psm_active) flags |= (1 << 4);
count++;
TelemetrySnapshot tlm = {
count,
millis() / 1000UL,
boot_count,
last_reset_cause,
flags,
vbat,
vdd,
mcu_t,
radio_t,
t,
dew_pt,
h,
r,
cap,
gps.fix,
gps.lat,
gps.lon,
gps.alt,
gps.speed_kmh,
gps.heading,
gps.climb_ms,
dist_km,
bearing_deg,
gps.hdop,
(uint8_t)gps.sats_vis
};
// 1. Transmit TT&C Telemetry (VCID 0) on 434.500 MHz
transmit_channel_ping_pong(FREQ_TLM_MHZ, false, tlm);
// 2. Every Nth cycle, hop to 434.800 MHz and transmit Payload JPEG (VCID 1)
if ((count % IMG_EVERY_N_CYCLES) == 0) {
delay(250);
transmit_channel_ping_pong(FREQ_IMG_MHZ, true, tlm);
}
low_power_pause(TX_PAUSE_MS);
}