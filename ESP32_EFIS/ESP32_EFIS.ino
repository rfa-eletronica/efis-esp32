/**
 * ============================================================================
 *  ESP32 AVIONICS PRIMARY FLIGHT DISPLAY (EFIS / AHRS) - v7
 *  ESP32-S3 + ST7789 240x320 (SPI2 DMA) + MPU6050 / GY-521 (I2C 400 kHz)
 *
 *  Arquitetura:
 *    - Core 0 (200 Hz): Aquisicao I2C MPU6050, auto-calibracao no boot (1.5 s),
 *                       compensacao termica via NVS e filtro de Mahony adaptativo.
 *    - Core 1 (60 FPS): Renderizacao via LovyanGFX em faixas (tiles) com DMA
 *                       e double-buffering em DRAM, gradiente atmosferico Q12,
 *                       escala de pitch ampliada e barra de Rate-of-Turn.
 *
 *  Alteracoes da v7:
 *    - Horizonte artificial em largura total (240 px).
 *    - Leituras de G-LD e TEMP em caixas compactas nos cantos superiores.
 * ============================================================================
 */

// ============================================================================
// 0. CONFIGURACAO DO USUARIO
// ============================================================================
// Orientacao fisica da placa:
//   0 = Horizontal (placa deitada)
//   1 = Vertical   (placa em pe, estilo painel)
#define BOARD_ORIENTATION   0

// Inversao de cores do painel ST7789 (true caso o modulo IPS exija INVON)
#define TFT_INVERT          false

// Rotacao do display (2 = retrato com ESP32 no topo e MPU6050 na base)
#define TFT_ROTATION        2

// Frequencia SPI do display (reduzir para 40000000UL em caso de ruido nos jumpers)
#define SPI_FREQ_HZ         80000000UL

#if (BOARD_ORIENTATION != 0) && (BOARD_ORIENTATION != 1)
  #error "BOARD_ORIENTATION deve ser 0 (Horizontal) ou 1 (Vertical)."
#endif

// ============================================================================
// INCLUDES
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <LovyanGFX.hpp>
#include <math.h>
#include <esp_timer.h>

// ============================================================================
// 1. PINAGEM (ESP32-S3 SPI2/FSPI + I2C DEDICADO)
// ============================================================================
#define TFT_SCLK_PIN        12
#define TFT_MOSI_PIN        11
#define TFT_CS_PIN          10
#define TFT_DC_PIN          9
#define TFT_RST_PIN         8
#define TFT_BL_PIN          7

#define I2C_SDA_PIN         4
#define I2C_SCL_PIN         5
#define I2C_FREQ_HZ         400000
#define MPU6050_ADDR        0x68

#if CONFIG_IDF_TARGET_ESP32S3
  #define TFT_SPI_HOST      SPI2_HOST
#else
  #define TFT_SPI_HOST      VSPI_HOST
#endif

// Dimensoes do display (240x320) e geometria dos tiles DMA
static constexpr int16_t  SCREEN_W      = 240;
static constexpr int16_t  SCREEN_H      = 320;
static constexpr int16_t  TILE_H        = 32;    // 10 tiles (15.36 KB por buffer)
static constexpr int16_t  NUM_TILES     = SCREEN_H / TILE_H;

// Layout do EFIS em retrato (240x320)
static constexpr int16_t  HDG_BAR_H     = 38;    // Heading (0..31) + Rate-of-Turn (32..37)
static constexpr int16_t  BOT_BAR_Y     = 264;   // Telemetria e status (264..319)
static constexpr int16_t  HORIZ_X0      = 0;
static constexpr int16_t  HORIZ_X1      = SCREEN_W - 1;
static constexpr int16_t  HORIZ_W       = SCREEN_W;
static constexpr int16_t  CX            = 120;   // Centro horizontal do horizonte
static constexpr int16_t  CY            = 150;   // Centro vertical (boresight)
static constexpr float    PX_PER_DEG    = 3.0f;  // Escala vertical de pitch

// Registradores MPU6050
static constexpr uint8_t  REG_SMPLRT_DIV    = 0x19;
static constexpr uint8_t  REG_CONFIG        = 0x1A;
static constexpr uint8_t  REG_GYRO_CONFIG   = 0x1B;
static constexpr uint8_t  REG_ACCEL_CONFIG  = 0x1C;
static constexpr uint8_t  REG_ACCEL_XOUT_H  = 0x3B;
static constexpr uint8_t  REG_PWR_MGMT_1    = 0x6B;
static constexpr uint8_t  REG_WHO_AM_I      = 0x75;

// Fatores de escala MPU6050 (+/-500 dps e +/-4 g)
static constexpr float    GYRO_SENS_LSB     = 65.5f;
static constexpr float    ACCEL_SENS_LSB    = 8192.0f;
static constexpr float    DEG2RAD           = 0.017453292519943295f;
static constexpr float    RAD2DEG           = 57.295779513082320876f;

// Paleta de cores RGB565
static constexpr uint16_t COL_WHITE         = 0xFFFF;
static constexpr uint16_t COL_BLACK         = 0x0000;
static constexpr uint16_t COL_YELLOW        = 0xFFE0;
static constexpr uint16_t COL_GOLD          = 0xFEA0;
static constexpr uint16_t COL_AMBER         = 0xFD20;
static constexpr uint16_t COL_RED           = 0xF800;
static constexpr uint16_t COL_GREEN         = 0x07E0;
static constexpr uint16_t COL_CYAN          = 0x07FF;
static constexpr uint16_t COL_MAGENTA       = 0xF81F;
static constexpr uint16_t COL_PANEL_BG      = 0x0862;
static constexpr uint16_t COL_BOX_BG        = 0x0021;
static constexpr uint16_t COL_PANEL_LINE    = 0x4A69;
static constexpr uint16_t COL_DARK_GRAY     = 0x2124;
static constexpr uint16_t COL_LIGHT_GRAY    = 0xB596;

// ============================================================================
// 2. TIPOS E ESTRUTURAS
// ============================================================================
static constexpr uint32_t CAL_MAGIC        = 0xEF15CA16; // Assinatura de validacao NVS
static constexpr int      CAL_SAMPLES      = 1000;       // 5.0 s a 200 Hz (T1/T2)
static constexpr int      BOOT_CAL_SAMPLES = 300;        // 1.5 s a 200 Hz (Auto-Cal)

struct ThermalCal {
  uint32_t magic;
  bool     hasT1;
  bool     hasT2;
  float    T1;          // Temperatura de referencia T1 (frio) em C
  float    b1[3];       // Bias raw do giroscopio em T1 (deg/s)
  float    T2;          // Temperatura de referencia T2 (quente) em C
  float    b2[3];       // Bias raw do giroscopio em T2 (deg/s)
  float    k[3];        // Coeficiente linear (deg/s por C): (b2 - b1) / (T2 - T1)
  float    accelZBias;  // Offset de gravidade no eixo Z (BOARD_ORIENTATION=0)
  float    accelXBias;  // Offset de gravidade no eixo X (BOARD_ORIENTATION=1)
};

enum CalCommand : uint8_t {
  CAL_IDLE = 0,
  CAL_REQ_T1,
  CAL_REQ_T2,
  CAL_REQ_RESET,
  CAL_REQ_ZERO_HDG,
  CAL_REQ_RECAL
};

struct FlightState {
  float   rollDeg;         // Graus (-180 a +180, asa direita baixa > 0)
  float   pitchDeg;        // Graus (-90 a +90, nariz acima > 0)
  float   headingDeg;      // Graus (0 a 359.9, Yaw relativo)
  float   yawRateDps;      // Taxa de guinada filtrada (deg/s, horario > 0)
  float   slipG;           // Aceleracao lateral filtrada para o inclinometro
  float   gLoad;           // Fator de carga normal (+1.0 G nivelado)
  float   gLoadMax;        // Pico maximo de G registrado
  float   gLoadMin;        // Pico minimo de G registrado
  float   tempC;           // Temperatura interna do MPU6050 (C)
  float   kpEffective;     // Ganho Kp efetivo do filtro de Mahony
  float   activeBias[3];   // Bias de giroscopio aplicado (deg/s)
  float   accelGravBias;   // Offset do eixo de gravidade aplicado (g)
  bool    centripetalRej;  // true quando rejeicao de aceleracao/curva esta ativa
  uint8_t calStatus;       // 0 = sem cal, 1 = AUTO CAL, 2 = CAL T1, 3 = TCAL OK (T1+T2)
  uint8_t calActiveMode;   // 0 = inativo, 1 = CAL T1, 2 = CAL T2, 3 = AUTO-CAL boot
  uint8_t calProgressPct;  // 0..100%
  bool    sensorOk;
};

struct MpuRaw {
  int16_t ax, ay, az;
  int16_t temp;
  int16_t gx, gy, gz;
};

struct FramePrecomp {
  float   sinR;
  float   cosR;
  float   pitchPx;
  int32_t sinFp;     // Ponto fixo Q12 para o gradiente rotacionado
  int32_t cosFp;
  int32_t pitchFp;
  int     fpsDisplay;
};

// ============================================================================
// 3. DRIVER LOVYANGFX (ST7789 SPI + DMA) E GLOBAIS INTER-CORE
// ============================================================================
class LGFX_EFIS : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI      _bus;
  lgfx::Light_PWM    _light;

public:
  LGFX_EFIS() {
    {
      auto cfg = _bus.config();
      cfg.spi_host    = TFT_SPI_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = SPI_FREQ_HZ;
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = true;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = TFT_SCLK_PIN;
      cfg.pin_mosi    = TFT_MOSI_PIN;
      cfg.pin_miso    = -1;
      cfg.pin_dc      = TFT_DC_PIN;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs           = TFT_CS_PIN;
      cfg.pin_rst          = TFT_RST_PIN;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 320;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = false;
      cfg.invert           = TFT_INVERT;
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl      = TFT_BL_PIN;
      cfg.invert      = false;
      cfg.freq        = 12000;
      cfg.pwm_channel = 0;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

static LGFX_EFIS   tft;
static LGFX_Sprite tileBuf[2]; // Double-buffer DMA (~30.7 KB na DRAM interna)

// LUTs pre-swapped RGB565 para gradiente atmosferico de ceu e solo (256 bytes)
static uint16_t g_skyLutSwap[64];
static uint16_t g_gndLutSwap[64];
static uint16_t g_whiteSwap = 0xFFFF;

static portMUX_TYPE g_stateMux = portMUX_INITIALIZER_UNLOCKED;
static FlightState  g_flightState = {
  0, 0, 0, 0, 0, 1.0f, 1.0f, 1.0f, 25.0f, 1.2f,
  {0, 0, 0}, 0.0f, false, 0, 3, 0, false
};
static ThermalCal   g_tcal = {};
static volatile uint8_t g_pendingCmd = CAL_IDLE;

static Preferences prefs;

// Funcoes auxiliares matematicas inline
static inline int16_t i16min(int16_t a, int16_t b) { return (a < b) ? a : b; }
static inline int16_t i16max(int16_t a, int16_t b) { return (a > b) ? a : b; }
static inline int     imin_i(int a, int b)         { return (a < b) ? a : b; }
static inline int     imax_i(int a, int b)         { return (a > b) ? a : b; }
static inline float   clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline uint16_t rgbToSwap565(uint8_t r, uint8_t g, uint8_t b) {
  uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
  return (uint16_t)((c >> 8) | (c << 8));
}

static void initColorLuts() {
  for (int i = 0; i < 64; ++i) {
    float t = (float)i / 63.0f;
    float s = powf(t, 0.78f);

    // Ceu: azul horizonte (72,174,255) -> azul cobalto (8,46,138)
    uint8_t sr = (uint8_t)(72.0f  + (8.0f   - 72.0f)  * s);
    uint8_t sg = (uint8_t)(174.0f + (46.0f  - 174.0f) * s);
    uint8_t sb = (uint8_t)(255.0f + (138.0f - 255.0f) * s);
    g_skyLutSwap[i] = rgbToSwap565(sr, sg, sb);

    // Solo: ocre no horizonte (168,98,36) -> marrom escuro (60,28,8)
    uint8_t gr = (uint8_t)(168.0f + (60.0f - 168.0f) * s);
    uint8_t gg = (uint8_t)(98.0f  + (28.0f - 98.0f)  * s);
    uint8_t gb = (uint8_t)(36.0f  + (8.0f  - 36.0f)  * s);
    g_gndLutSwap[i] = rgbToSwap565(gr, gg, gb);
  }
  g_whiteSwap = rgbToSwap565(255, 255, 255);
}

// Converte os eixos nativos do MPU6050 para o referencial aeronautico FRD (Forward-Right-Down)
static inline void mapMpuToFRD(float axRawG, float ayRawG, float azRawG,
                               float gxDps, float gyDps, float gzDps,
                               float gravBias,
                               float& axFRD, float& ayFRD, float& azFRD,
                               float& gxFRD, float& gyFRD, float& gzFRD) {
#if BOARD_ORIENTATION == 0
  // Horizontal (deitada): +X_FRD = -X_mpu, +Y_FRD = +Y_mpu, +Z_FRD = -(Z_mpu - bias)
  axFRD = -axRawG;
  ayFRD =  ayRawG;
  azFRD = -(azRawG - gravBias);

  gxFRD = -gxDps * DEG2RAD;
  gyFRD =  gyDps * DEG2RAD;
  gzFRD = -gzDps * DEG2RAD;
#else
  // Vertical (em pe): +X_FRD = -Z_mpu, +Y_FRD = +Y_mpu, +Z_FRD = +(X_mpu - bias)
  axFRD = -azRawG;
  ayFRD =  ayRawG;
  azFRD =  (axRawG - gravBias);

  gxFRD = -gzDps * DEG2RAD;
  gyFRD =  gyDps * DEG2RAD;
  gzFRD =  gxDps * DEG2RAD;
#endif
}

// ============================================================================
// 4. PERSISTENCIA NVS (CALIBRACAO TERMICA + OFFSET DE GRAVIDADE)
// ============================================================================
static void initDefaultThermalCal(ThermalCal& c) {
  memset(&c, 0, sizeof(ThermalCal));
  c.magic = CAL_MAGIC;
  c.T1    = 25.0f;
}

static void loadThermalCal() {
  prefs.begin("efis_tcal", true);
  size_t len = prefs.getBytesLength("cal");
  ThermalCal tmp;
  if (len == sizeof(ThermalCal) &&
      prefs.getBytes("cal", &tmp, sizeof(ThermalCal)) == sizeof(ThermalCal) &&
      tmp.magic == CAL_MAGIC) {
    g_tcal = tmp;
  } else {
    initDefaultThermalCal(g_tcal);
  }
  prefs.end();
}

static void saveThermalCal(const ThermalCal& c) {
  prefs.begin("efis_tcal", false);
  prefs.putBytes("cal", &c, sizeof(ThermalCal));
  prefs.end();
}

static void printThermalStatus() {
  ThermalCal c;
  FlightState st;
  taskENTER_CRITICAL(&g_stateMux);
  c  = g_tcal;
  st = g_flightState;
  taskEXIT_CRITICAL(&g_stateMux);

  const char* calDesc = "NAO CALIBRADO";
  if      (st.calStatus == 3) calDesc = "TCAL COMPLETA (2 Pontos NVS)";
  else if (st.calStatus == 2) calDesc = "PARCIAL NVS (Apenas T1)";
  else if (st.calStatus == 1) calDesc = "AUTO-CAL (Boot Imovel)";

  Serial.println(F("\n--- STATUS CALIBRACAO EFIS v7 ---"));
  Serial.printf("Orientacao         : %s (BOARD_ORIENTATION=%d)\n",
                (BOARD_ORIENTATION == 0) ? "HORIZONTAL" : "VERTICAL",
                BOARD_ORIENTATION);
  Serial.printf("Sensor MPU6050     : %s | Temp: %.2f C\n",
                st.sensorOk ? "ONLINE" : "OFFLINE", st.tempC);
  Serial.printf("Estado Calibracao  : %s\n", calDesc);
  if (c.hasT1) {
    Serial.printf("NVS T1 (Frio)      : %.2f C | Bias [dps]: X=%+.4f, Y=%+.4f, Z=%+.4f\n",
                  c.T1, c.b1[0], c.b1[1], c.b1[2]);
  }
  if (c.hasT2) {
    Serial.printf("NVS T2 (Quente)    : %.2f C | Bias [dps]: X=%+.4f, Y=%+.4f, Z=%+.4f\n",
                  c.T2, c.b2[0], c.b2[1], c.b2[2]);
    Serial.printf("Coef. k [dps/C]    : kX=%+.5f, kY=%+.5f, kZ=%+.5f\n",
                  c.k[0], c.k[1], c.k[2]);
  }
  Serial.printf("Bias Gyro Efetivo  : X=%+.4f, Y=%+.4f, Z=%+.4f dps\n",
                st.activeBias[0], st.activeBias[1], st.activeBias[2]);
  Serial.printf("Offset Accel Grav  : %+.4f g (%s)\n",
                st.accelGravBias, (BOARD_ORIENTATION == 0) ? "Eixo Z" : "Eixo X");
  Serial.printf("Atitude Atual      : Roll=%+.1f  Pitch=%+.1f  Hdg=%.1f  G=%.2f (Min=%.2f/Max=%.2f)  Kp=%.2f  REJ=%s\n",
                st.rollDeg, st.pitchDeg, st.headingDeg, st.gLoad, st.gLoadMin, st.gLoadMax,
                st.kpEffective, st.centripetalRej ? "ON" : "OFF");
  Serial.println(F("Comandos: RECAL | CAL_T1 | CAL_T2 | CAL_STATUS | CAL_RESET | ZERO_HDG | RESET_G\n"));
}

// ============================================================================
// 5. DRIVER MPU6050 (I2C 400 KHZ)
// ============================================================================
static bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

static bool mpuInit() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQ_HZ);
  Wire.setTimeOut(10);

  delay(50);
  if (!mpuWriteReg(REG_PWR_MGMT_1, 0x80)) return false; // Reset
  delay(100);
  if (!mpuWriteReg(REG_PWR_MGMT_1, 0x01)) return false; // Clock PLL com referencia X
  delay(20);

  if (!mpuWriteReg(REG_CONFIG,       0x03)) return false; // DLPF = 42 Hz (taxa base 1 kHz)
  if (!mpuWriteReg(REG_SMPLRT_DIV,   0x04)) return false; // 1000 / (1 + 4) = 200 Hz
  if (!mpuWriteReg(REG_GYRO_CONFIG,  0x08)) return false; // +/- 500 deg/s
  if (!mpuWriteReg(REG_ACCEL_CONFIG, 0x08)) return false; // +/- 4 g

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1) != 1) return false;
  uint8_t who = Wire.read();
  return (who == 0x68 || who == 0x70 || who == 0x72 || who == 0x98);
}

static bool mpuReadBurst(MpuRaw& out) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; ++i) b[i] = Wire.read();

  out.ax   = (int16_t)((b[0]  << 8) | b[1]);
  out.ay   = (int16_t)((b[2]  << 8) | b[3]);
  out.az   = (int16_t)((b[4]  << 8) | b[5]);
  out.temp = (int16_t)((b[6]  << 8) | b[7]);
  out.gx   = (int16_t)((b[8]  << 8) | b[9]);
  out.gy   = (int16_t)((b[10] << 8) | b[11]);
  out.gz   = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

// ============================================================================
// 6. FILTRO DE MAHONY ADAPTATIVO COM REJEICAO CENTRIPETA (CORE 0 @ 200 HZ)
// ============================================================================
class MahonyAHRS {
public:
  float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
  float intFBx = 0.0f, intFBy = 0.0f, intFBz = 0.0f;
  float turnRateFiltDps = 0.0f;
  float signedYawRateDps = 0.0f;
  float lastKp = 1.2f;
  bool  rejectActive = false;

  static constexpr float KP_BASE = 1.20f;
  static constexpr float KI_BASE = 0.04f;
  static constexpr float KP_INIT = 8.00f;

  // Inicializa Roll e Pitch a partir do vetor acelerometro em FRD
  void initFromAccel(float ax, float ay, float az) {
    float aMag = sqrtf(ax * ax + ay * ay + az * az);
    if (aMag < 0.2f) return;

    float roll  = atan2f(-ay, -az);
    float pitch = atan2f(ax, sqrtf(ay * ay + az * az));

    float cr = cosf(roll  * 0.5f), sr = sinf(roll  * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    q0 = cr * cp;
    q1 = sr * cp;
    q2 = cr * sp;
    q3 = -sr * sp;
    intFBx = intFBy = intFBz = 0.0f;
    turnRateFiltDps  = 0.0f;
    signedYawRateDps = 0.0f;
  }

  void resetYaw() {
    float roll, pitch, yaw;
    getEulerRad(roll, pitch, yaw);
    float cr = cosf(roll  * 0.5f), sr = sinf(roll  * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    q0 = cr * cp;
    q1 = sr * cp;
    q2 = cr * sp;
    q3 = -sr * sp;
  }

  // Entradas em FRD: gx/gy/gz em rad/s | ax/ay/az em g (repouso nivelado: 0, 0, -1 g)
  void update(float gx, float gy, float gz,
              float ax, float ay, float az,
              float dt, bool fastAlign) {

    const float aMag = sqrtf(ax * ax + ay * ay + az * az);
    const float aErr = fabsf(aMag - 1.0f);

    // Vetor "UP" inercial (-Z_NED) projetado no referencial do corpo (FRD)
    const float vx = -2.0f * (q1 * q3 - q0 * q2);
    const float vy = -2.0f * (q0 * q1 + q2 * q3);
    const float vz = -(q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);

    // Taxa de guinada inercial (projecao de omega no eixo +Down)
    const float yawRateNowDps = (gx * (-vx) + gy * (-vy) + gz * (-vz)) * RAD2DEG;
    signedYawRateDps += 0.12f * (yawRateNowDps - signedYawRateDps);      // LPF ~4 Hz (visual)
    turnRateFiltDps  += 0.04f * (fabsf(yawRateNowDps) - turnRateFiltDps); // LPF ~1.3 Hz (rejeicao)

    // Rejeicao por divergencia da gravidade (zona morta 0.12 g -> corte 0.35 g)
    float wMag = 1.0f;
    if (aErr >= 0.35f) {
      wMag = 0.0f;
    } else if (aErr > 0.12f) {
      float t = (aErr - 0.12f) / 0.23f;
      wMag = (1.0f - t) * (1.0f - t);
    }

    // Rejeicao por curva sustentada (zona morta 4.0 dps -> corte 12.0 dps)
    float wTurn = 1.0f;
    if (turnRateFiltDps >= 12.0f) {
      wTurn = 0.0f;
    } else if (turnRateFiltDps > 4.0f) {
      wTurn = 1.0f - (turnRateFiltDps - 4.0f) / 8.0f;
    }

    const float weight = fastAlign ? 1.0f : (wMag * wTurn);
    const float kpEff  = (fastAlign ? KP_INIT : KP_BASE) * weight;
    const float kiEff  = (fastAlign ? 0.0f    : KI_BASE) * weight;

    lastKp       = kpEff;
    rejectActive = (!fastAlign && weight < 0.35f);

    if (kpEff > 1e-4f && aMag > 0.2f) {
      const float invMag = 1.0f / aMag;
      const float nax = ax * invMag;
      const float nay = ay * invMag;
      const float naz = az * invMag;

      const float ex = nay * vz - naz * vy;
      const float ey = naz * vx - nax * vz;
      const float ez = nax * vy - nay * vx;

      if (kiEff > 0.0f) {
        intFBx += kiEff * ex * dt;
        intFBy += kiEff * ey * dt;
        intFBz += kiEff * ez * dt;
        intFBx = clampf(intFBx, -0.10f, 0.10f);
        intFBy = clampf(intFBy, -0.10f, 0.10f);
        intFBz = clampf(intFBz, -0.10f, 0.10f);
      }

      gx += kpEff * ex + intFBx;
      gy += kpEff * ey + intFBy;
      gz += kpEff * ez + intFBz;
    } else {
      gx += intFBx;
      gy += intFBy;
      gz += intFBz;
    }

    const float halfDt = 0.5f * dt;
    const float dq0 = (-q1 * gx - q2 * gy - q3 * gz) * halfDt;
    const float dq1 = ( q0 * gx + q2 * gz - q3 * gy) * halfDt;
    const float dq2 = ( q0 * gy - q1 * gz + q3 * gx) * halfDt;
    const float dq3 = ( q0 * gz + q1 * gy - q2 * gx) * halfDt;

    q0 += dq0;
    q1 += dq1;
    q2 += dq2;
    q3 += dq3;

    const float invNorm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= invNorm;
    q1 *= invNorm;
    q2 *= invNorm;
    q3 *= invNorm;
  }

  void getEulerRad(float& roll, float& pitch, float& yaw) const {
    roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    sinp = clampf(sinp, -1.0f, 1.0f);
    pitch = asinf(sinp);
    yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
  }
};

static MahonyAHRS ahrs;
static volatile bool g_resetGMaxReq = false;

static void ahrsTask(void* param) {
  (void)param;

  bool sensorOk = mpuInit();
  if (!sensorOk) {
    Serial.println(F("[ERRO] MPU6050 nao encontrado no barramento I2C (SDA=4, SCL=5)."));
  }

  float tempFiltC = 25.0f;
  float slipFiltG = 0.0f;
  float gLoadFilt = 1.0f;
  float gLoadMax  = 1.0f;
  float gLoadMin  = 1.0f;
  bool  firstSample = true;
  bool  quatInited  = false;

  // Auto-calibracao de boot (aplicada em RAM mesmo sem dados na NVS)
  bool  hasBootCal        = false;
  float bootBias[3]       = {0.0f, 0.0f, 0.0f};
  float bootAccelGravBias = (BOARD_ORIENTATION == 0) ? g_tcal.accelZBias : g_tcal.accelXBias;

  // calMode: 0 = inativo, 1 = CAL_T1 (5 s NVS), 2 = CAL_T2 (5 s NVS), 3 = AUTO-CAL (1.5 s RAM)
  uint8_t calMode    = sensorOk ? 3 : 0;
  int     calTarget  = BOOT_CAL_SAMPLES;
  int     calCount   = 0;
  double  sumG[3]    = {0, 0, 0};
  double  sumA[3]    = {0, 0, 0};
  double  sumTemp    = 0.0;
  float   prevG[3]   = {0, 0, 0};

  if (calMode == 3) {
    Serial.printf("[AUTO-CAL] Modo %s: calibrando giroscopio e gravidade (1.5 s). Mantenha imovel.\n",
                  (BOARD_ORIENTATION == 0) ? "HORIZONTAL" : "VERTICAL");
  }

  int64_t bootUs     = esp_timer_get_time();
  int64_t prevUs     = bootUs;
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t periodTicks = pdMS_TO_TICKS(5); // 200 Hz

  for (;;) {
    vTaskDelayUntil(&lastWake, periodTicks);

    // Processa comandos recebidos pela Serial
    uint8_t cmd = g_pendingCmd;
    if (cmd != CAL_IDLE) {
      g_pendingCmd = CAL_IDLE;
      if (cmd == CAL_REQ_T1 || cmd == CAL_REQ_T2 || cmd == CAL_REQ_RECAL) {
        if (cmd == CAL_REQ_T2 && !g_tcal.hasT1) {
          Serial.println(F("[CAL] Erro: execute CAL_T1 (a frio) antes de CAL_T2."));
        } else {
          calMode   = (cmd == CAL_REQ_T1) ? 1 : ((cmd == CAL_REQ_T2) ? 2 : 3);
          calTarget = (calMode == 3) ? BOOT_CAL_SAMPLES : CAL_SAMPLES;
          calCount  = 0;
          sumG[0] = sumG[1] = sumG[2] = 0.0;
          sumA[0] = sumA[1] = sumA[2] = 0.0;
          sumTemp = 0.0;
          if (calMode == 3) {
            Serial.println(F("[AUTO-CAL] Refazendo calibracao rapida (1.5 s). Mantenha imovel."));
          } else {
            Serial.printf("[CAL] Iniciando CAL_T%u (%d amostras / 5 s). Mantenha o sensor imovel.\n",
                          calMode, calTarget);
          }
        }
      } else if (cmd == CAL_REQ_RESET) {
        ThermalCal blank;
        initDefaultThermalCal(blank);
        saveThermalCal(blank);
        hasBootCal        = false;
        bootAccelGravBias = 0.0f;
        bootBias[0] = bootBias[1] = bootBias[2] = 0.0f;
        taskENTER_CRITICAL(&g_stateMux);
        g_tcal = blank;
        taskEXIT_CRITICAL(&g_stateMux);
        Serial.println(F("[CAL] Calibracao NVS apagada. Execute RECAL ou CAL_T1 com a placa parada."));
      } else if (cmd == CAL_REQ_ZERO_HDG) {
        ahrs.resetYaw();
        Serial.println(F("[EFIS] Heading relativo zerado (000 deg)."));
      }
    }

    if (g_resetGMaxReq) {
      g_resetGMaxReq = false;
      gLoadMax = 1.0f;
      gLoadMin = 1.0f;
    }

    if (!sensorOk) {
      static uint32_t retryCnt = 0;
      if (++retryCnt >= 200) {
        retryCnt = 0;
        sensorOk = mpuInit();
        if (sensorOk) {
          calMode   = 3;
          calTarget = BOOT_CAL_SAMPLES;
          calCount  = 0;
          sumG[0] = sumG[1] = sumG[2] = 0.0;
          sumA[0] = sumA[1] = sumA[2] = 0.0;
          sumTemp = 0.0;
        }
      }
      taskENTER_CRITICAL(&g_stateMux);
      g_flightState.sensorOk = false;
      taskEXIT_CRITICAL(&g_stateMux);
      continue;
    }

    MpuRaw raw;
    if (!mpuReadBurst(raw)) continue;

    int64_t nowUs = esp_timer_get_time();
    float dt = (float)(nowUs - prevUs) * 1e-6f;
    prevUs = nowUs;
    dt = clampf(dt, 0.001f, 0.05f);

    // 1) Conversao fisica nos eixos nativos do sensor
    float tempRawC = ((float)raw.temp / 340.0f) + 36.53f;
    if (firstSample) {
      tempFiltC   = tempRawC;
      firstSample = false;
    } else {
      tempFiltC += 0.01f * (tempRawC - tempFiltC);
    }

    float axRawG   = (float)raw.ax / ACCEL_SENS_LSB;
    float ayRawG   = (float)raw.ay / ACCEL_SENS_LSB;
    float azRawG   = (float)raw.az / ACCEL_SENS_LSB;

    float gxRawDps = (float)raw.gx / GYRO_SENS_LSB;
    float gyRawDps = (float)raw.gy / GYRO_SENS_LSB;
    float gzRawDps = (float)raw.gz / GYRO_SENS_LSB;

    // 2) Coleta de calibracao (AUTO-CAL 1.5 s ou CAL_T1/CAL_T2 5.0 s)
    if (calMode != 0) {
      bool moved = (calCount > 0) &&
                   (fabsf(gxRawDps - prevG[0]) > 4.0f ||
                    fabsf(gyRawDps - prevG[1]) > 4.0f ||
                    fabsf(gzRawDps - prevG[2]) > 4.0f);
      prevG[0] = gxRawDps; prevG[1] = gyRawDps; prevG[2] = gzRawDps;

      if (moved) {
        if (calMode == 3) {
          Serial.println(F("[AUTO-CAL] Movimento detectado no boot; seguindo sem recalibracao."));
        } else {
          Serial.println(F("[CAL] Abortada por movimento. Mantenha a placa imovel e tente novamente."));
        }
        calMode = 0;
      } else {
        sumG[0] += gxRawDps;
        sumG[1] += gyRawDps;
        sumG[2] += gzRawDps;
        sumA[0] += axRawG;
        sumA[1] += ayRawG;
        sumA[2] += azRawG;
        sumTemp += tempFiltC;
        calCount++;

        if (calCount >= calTarget) {
          float avgT = (float)(sumTemp / calTarget);
          float avgB[3] = {
            (float)(sumG[0] / calTarget),
            (float)(sumG[1] / calTarget),
            (float)(sumG[2] / calTarget)
          };
          float avgA[3] = {
            (float)(sumA[0] / calTarget),
            (float)(sumA[1] / calTarget),
            (float)(sumA[2] / calTarget)
          };

          // Estima o offset de gravidade se a placa estiver nivelada na orientacao configurada
          float measuredGravBias = bootAccelGravBias;
#if BOARD_ORIENTATION == 0
          // Horizontal: gravidade em +Z_mpu (~ +1.0 g)
          if (fabsf(avgA[0]) < 0.18f && fabsf(avgA[1]) < 0.18f &&
              avgA[2] > 0.72f && avgA[2] < 1.32f) {
            measuredGravBias = clampf(avgA[2] - 1.0f, -0.30f, 0.30f);
          }
#else
          // Vertical: gravidade em -X_mpu (~ -1.0 g)
          if (fabsf(avgA[1]) < 0.18f && fabsf(avgA[2]) < 0.18f &&
              avgA[0] < -0.72f && avgA[0] > -1.32f) {
            measuredGravBias = clampf(avgA[0] + 1.0f, -0.30f, 0.30f);
          }
#endif

          if (calMode == 3) {
            bootBias[0]       = avgB[0];
            bootBias[1]       = avgB[1];
            bootBias[2]       = avgB[2];
            bootAccelGravBias = measuredGravBias;
            hasBootCal        = true;

            float axF, ayF, azF, gxF, gyF, gzF;
            mapMpuToFRD(avgA[0], avgA[1], avgA[2], 0, 0, 0, bootAccelGravBias,
                        axF, ayF, azF, gxF, gyF, gzF);
            ahrs.initFromAccel(axF, ayF, azF);
            quatInited = true;
            gLoadFilt  = 1.0f;
            gLoadMax   = 1.0f;
            gLoadMin   = 1.0f;

            Serial.printf("[AUTO-CAL] Concluida (T=%.2f C) | Bias=[%+.3f, %+.3f, %+.3f] dps | GravOff=%+.3f g\n",
                          avgT, bootBias[0], bootBias[1], bootBias[2], bootAccelGravBias);
          } else {
            ThermalCal nextCal = g_tcal;
            bool okToSave = true;

            if (calMode == 1) {
              nextCal.magic = CAL_MAGIC;
              nextCal.hasT1 = true;
              nextCal.T1    = avgT;
#if BOARD_ORIENTATION == 0
              nextCal.accelZBias = measuredGravBias;
#else
              nextCal.accelXBias = measuredGravBias;
#endif
              bootAccelGravBias  = measuredGravBias;
              for (int i = 0; i < 3; ++i) nextCal.b1[i] = avgB[i];
              if (nextCal.hasT2 && fabsf(nextCal.T2 - nextCal.T1) >= 2.0f) {
                for (int i = 0; i < 3; ++i)
                  nextCal.k[i] = (nextCal.b2[i] - nextCal.b1[i]) / (nextCal.T2 - nextCal.T1);
              } else {
                nextCal.hasT2 = false;
                for (int i = 0; i < 3; ++i) nextCal.k[i] = 0.0f;
              }
            } else {
              float deltaT = avgT - nextCal.T1;
              if (fabsf(deltaT) < 2.0f) {
                Serial.printf("[CAL] Erro: Delta T = %.2f C insuficiente (minimo 2.0 C).\n", deltaT);
                okToSave = false;
              } else {
                nextCal.hasT2 = true;
                nextCal.T2    = avgT;
                for (int i = 0; i < 3; ++i) {
                  nextCal.b2[i] = avgB[i];
                  nextCal.k[i]  = (nextCal.b2[i] - nextCal.b1[i]) / deltaT;
                }
              }
            }

            if (okToSave) {
              saveThermalCal(nextCal);
              taskENTER_CRITICAL(&g_stateMux);
              g_tcal = nextCal;
              taskEXIT_CRITICAL(&g_stateMux);

              float axF, ayF, azF, gxF, gyF, gzF;
              mapMpuToFRD(avgA[0], avgA[1], avgA[2], 0, 0, 0, bootAccelGravBias,
                          axF, ayF, azF, gxF, gyF, gzF);
              ahrs.initFromAccel(axF, ayF, azF);
              quatInited = true;
              Serial.printf("[CAL] CAL_T%u salva na NVS (T=%.2f C).\n", calMode, avgT);
            }
          }
          calMode = 0;
        }
      }
    }

    // 3) Selecao do bias efetivo: compensacao termica NVS ou Auto-Cal de boot
    float biasX = 0.0f, biasY = 0.0f, biasZ = 0.0f;
    float nvsGravBias = (BOARD_ORIENTATION == 0) ? g_tcal.accelZBias : g_tcal.accelXBias;
    float effGravBias = g_tcal.hasT1 ? nvsGravBias : bootAccelGravBias;
    if (hasBootCal && fabsf(bootAccelGravBias) > 1e-4f) {
      effGravBias = bootAccelGravBias;
    }

    if (g_tcal.hasT1) {
      float dT = tempFiltC - g_tcal.T1;
      biasX = g_tcal.b1[0] + g_tcal.k[0] * dT;
      biasY = g_tcal.b1[1] + g_tcal.k[1] * dT;
      biasZ = g_tcal.b1[2] + g_tcal.k[2] * dT;
    } else if (hasBootCal) {
      biasX = bootBias[0];
      biasY = bootBias[1];
      biasZ = bootBias[2];
    }

    float gxCompDps = gxRawDps - biasX;
    float gyCompDps = gyRawDps - biasY;
    float gzCompDps = gzRawDps - biasZ;

    // 4) Mapeamento para FRD conforme BOARD_ORIENTATION
    float axFRD, ayFRD, azFRD, gxFRD, gyFRD, gzFRD;
    mapMpuToFRD(axRawG, ayRawG, azRawG,
                gxCompDps, gyCompDps, gzCompDps,
                effGravBias,
                axFRD, ayFRD, azFRD, gxFRD, gyFRD, gzFRD);

    if (!quatInited) {
      ahrs.initFromAccel(axFRD, ayFRD, azFRD);
      quatInited = true;
    }

    // 5) Fusao sensorial (Mahony adaptativo)
    bool fastAlign = (calMode == 3) || ((nowUs - bootUs) < 2000000LL);
    ahrs.update(gxFRD, gyFRD, gzFRD, axFRD, ayFRD, azFRD, dt, fastAlign);

    float rollRad, pitchRad, yawRad;
    ahrs.getEulerRad(rollRad, pitchRad, yawRad);

    float hdgDeg = yawRad * RAD2DEG;
    if (hdgDeg < 0.0f) hdgDeg += 360.0f;

    // 6) Filtragem dos instrumentos auxiliares (Slip/Skid e fator de carga G)
    slipFiltG += 0.06f * ((-ayFRD) - slipFiltG); // LPF ~2 Hz
    gLoadFilt += 0.12f * ((-azFRD) - gLoadFilt); // LPF ~4 Hz
    if (calMode != 3) {
      if (gLoadFilt > gLoadMax) gLoadMax = gLoadFilt;
      if (gLoadFilt < gLoadMin) gLoadMin = gLoadFilt;
    }

    uint8_t calSt = 0;
    if      (g_tcal.hasT2) calSt = 3;
    else if (g_tcal.hasT1) calSt = 2;
    else if (hasBootCal)   calSt = 1;

    // 7) Publicacao atomica do estado para o Core 1
    taskENTER_CRITICAL(&g_stateMux);
    g_flightState.rollDeg        = rollRad  * RAD2DEG;
    g_flightState.pitchDeg       = pitchRad * RAD2DEG;
    g_flightState.headingDeg     = hdgDeg;
    g_flightState.yawRateDps     = ahrs.signedYawRateDps;
    g_flightState.slipG          = slipFiltG;
    g_flightState.gLoad          = gLoadFilt;
    g_flightState.gLoadMax       = gLoadMax;
    g_flightState.gLoadMin       = gLoadMin;
    g_flightState.tempC          = tempFiltC;
    g_flightState.kpEffective    = ahrs.lastKp;
    g_flightState.activeBias[0]  = biasX;
    g_flightState.activeBias[1]  = biasY;
    g_flightState.activeBias[2]  = biasZ;
    g_flightState.accelGravBias  = effGravBias;
    g_flightState.centripetalRej = ahrs.rejectActive;
    g_flightState.calStatus      = calSt;
    g_flightState.calActiveMode  = calMode;
    g_flightState.calProgressPct = (calMode != 0 && calTarget > 0)
                                     ? (uint8_t)((calCount * 100) / calTarget) : 0;
    g_flightState.sensorOk       = true;
    taskEXIT_CRITICAL(&g_stateMux);

    static bool printedBootSummary = false;
    if (!printedBootSummary && calMode == 0) {
      printedBootSummary = true;
      printThermalStatus();
    }
  }
}

// ============================================================================
// 7. RENDERIZACAO DO PFD 240x320 EM FAIXAS DMA (CORE 1)
// ============================================================================
// 7.1 Horizonte artificial em largura total com gradiente atmosferico Q12
static void drawHorizonTile(LGFX_Sprite& spr, int16_t tileY, const FramePrecomp& pc) {
  const int16_t yStart = i16max(0, (int16_t)(HDG_BAR_H - tileY));
  const int16_t yEnd   = i16min(TILE_H, (int16_t)(BOT_BAR_Y - tileY));
  if (yStart >= yEnd) return;

  uint16_t* buf = (uint16_t*)spr.getBuffer();
  const int32_t sinFp   = pc.sinFp;
  const int32_t cosFp   = pc.cosFp;
  const int32_t pitchFp = pc.pitchFp;
  const int32_t dx0     = (int32_t)(HORIZ_X0 - CX);

  for (int16_t ly = yStart; ly < yEnd; ++ly) {
    const int32_t sy = (int32_t)(tileY + ly);
    int32_t d = dx0 * sinFp + (sy - CY) * cosFp - pitchFp;
    uint16_t* row = buf + (int32_t)ly * SCREEN_W;

    for (int16_t x = HORIZ_X0; x <= HORIZ_X1; ++x) {
      int32_t ad = (d < 0) ? -d : d;
      if (ad < 4915) {
        row[x] = g_whiteSwap;
      } else {
        int32_t idx = ad >> 13;
        if (idx > 63) idx = 63;
        row[x] = (d < 0) ? g_skyLutSwap[idx] : g_gndLutSwap[idx];
      }
      d += sinFp;
    }
  }
}

// 7.2 Escada de Pitch (solida no ceu, tracejada no solo, chevrons de recuperacao)
static void drawPitchLadderTile(LGFX_Sprite& spr, int16_t tileY,
                                const FlightState& st, const FramePrecomp& pc) {
  static constexpr int16_t CLIP_TOP   = 82;
  static constexpr int16_t CLIP_BOT   = 228;
  static constexpr int16_t CLIP_LEFT  = 22;
  static constexpr int16_t CLIP_RIGHT = 218;

  if (tileY + TILE_H <= CLIP_TOP || tileY > CLIP_BOT) return;

  const int16_t ly0 = i16max(0, (int16_t)(CLIP_TOP - tileY));
  const int16_t ly1 = i16min(TILE_H - 1, (int16_t)(CLIP_BOT - tileY));
  spr.setClipRect(CLIP_LEFT, ly0, CLIP_RIGHT - CLIP_LEFT + 1, ly1 - ly0 + 1);

  spr.setFont(&fonts::Font0);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);

  int degMin = ((int)floorf((st.pitchDeg - 35.0f) / 5.0f)) * 5;
  int degMax = ((int)ceilf ((st.pitchDeg + 35.0f) / 5.0f)) * 5;
  degMin = imax_i(degMin, -85);
  degMax = imin_i(degMax,  85);

  const float sinR = pc.sinR;
  const float cosR = pc.cosR;

  for (int deg = degMin; deg <= degMax; deg += 5) {
    if (deg == 0) continue;

    const float dp = (st.pitchDeg - (float)deg) * PX_PER_DEG;
    const float bx = (float)CX + dp * sinR;
    const float by = (float)CY + dp * cosR;

    const bool  major = (deg % 10 == 0);
    const float halfW = major ? 30.0f : 14.0f;

    const float reachY = halfW * fabsf(sinR) + 12.0f;
    if ((by + reachY) < (float)tileY || (by - reachY) >= (float)(tileY + TILE_H)) continue;

    if (deg > 0) {
      if (major) {
        const float gap = 8.0f;
        const float xL1 = bx - halfW * cosR, yL1 = by + halfW * sinR;
        const float xL2 = bx - gap   * cosR, yL2 = by + gap   * sinR;
        const float xR1 = bx + gap   * cosR, yR1 = by - gap   * sinR;
        const float xR2 = bx + halfW * cosR, yR2 = by - halfW * sinR;

        spr.drawLine((int16_t)xL1, (int16_t)yL1 - tileY, (int16_t)xL2, (int16_t)yL2 - tileY, COL_WHITE);
        spr.drawLine((int16_t)xR1, (int16_t)yR1 - tileY, (int16_t)xR2, (int16_t)yR2 - tileY, COL_WHITE);

        const float hxOff = 5.0f * sinR, hyOff = 5.0f * cosR;
        spr.drawLine((int16_t)xL1, (int16_t)yL1 - tileY,
                     (int16_t)(xL1 + hxOff), (int16_t)(yL1 + hyOff) - tileY, COL_WHITE);
        spr.drawLine((int16_t)xR2, (int16_t)yR2 - tileY,
                     (int16_t)(xR2 + hxOff), (int16_t)(yR2 + hyOff) - tileY, COL_WHITE);
      } else {
        const float x1 = bx - halfW * cosR, y1 = by + halfW * sinR;
        const float x2 = bx + halfW * cosR, y2 = by - halfW * sinR;
        spr.drawLine((int16_t)x1, (int16_t)y1 - tileY, (int16_t)x2, (int16_t)y2 - tileY, COL_WHITE);
      }
    } else {
      if (major) {
        static const float segs[4][2] = {{-30.0f, -21.0f}, {-16.0f, -8.0f}, {8.0f, 16.0f}, {21.0f, 30.0f}};
        for (int s = 0; s < 4; ++s) {
          float sx1 = bx + segs[s][0] * cosR, sy1 = by - segs[s][0] * sinR;
          float sx2 = bx + segs[s][1] * cosR, sy2 = by - segs[s][1] * sinR;
          spr.drawLine((int16_t)sx1, (int16_t)sy1 - tileY, (int16_t)sx2, (int16_t)sy2 - tileY, COL_WHITE);
        }
        const float xL1 = bx - halfW * cosR, yL1 = by + halfW * sinR;
        const float xR2 = bx + halfW * cosR, yR2 = by - halfW * sinR;
        const float hxOff = -5.0f * sinR, hyOff = -5.0f * cosR;
        spr.drawLine((int16_t)xL1, (int16_t)yL1 - tileY,
                     (int16_t)(xL1 + hxOff), (int16_t)(yL1 + hyOff) - tileY, COL_WHITE);
        spr.drawLine((int16_t)xR2, (int16_t)yR2 - tileY,
                     (int16_t)(xR2 + hxOff), (int16_t)(yR2 + hyOff) - tileY, COL_WHITE);
      } else {
        float xL1 = bx - 14.0f * cosR, yL1 = by + 14.0f * sinR;
        float xL2 = bx -  5.0f * cosR, yL2 = by +  5.0f * sinR;
        float xR1 = bx +  5.0f * cosR, yR1 = by -  5.0f * sinR;
        float xR2 = bx + 14.0f * cosR, yR2 = by - 14.0f * sinR;
        spr.drawLine((int16_t)xL1, (int16_t)yL1 - tileY, (int16_t)xL2, (int16_t)yL2 - tileY, COL_WHITE);
        spr.drawLine((int16_t)xR1, (int16_t)yR1 - tileY, (int16_t)xR2, (int16_t)yR2 - tileY, COL_WHITE);
      }
    }

    if (major) {
      char lbl[6];
      snprintf(lbl, sizeof(lbl), "%d", abs(deg));
      spr.setTextColor(COL_WHITE);
      const float lxL = bx - (halfW + 12.0f) * cosR;
      const float lyL = by + (halfW + 12.0f) * sinR;
      const float lxR = bx + (halfW + 12.0f) * cosR;
      const float lyR = by - (halfW + 12.0f) * sinR;
      spr.drawString(lbl, (int16_t)lxL, (int16_t)lyL - tileY);
      spr.drawString(lbl, (int16_t)lxR, (int16_t)lyR - tileY);
    }

    if (abs(deg) == 35 || abs(deg) == 50 || abs(deg) == 65) {
      const float dir = (deg > 0) ? 1.0f : -1.0f;
      const float tipX = bx + dir * 10.0f * sinR;
      const float tipY = by + dir * 10.0f * cosR;
      const float bL_x = bx - 12.0f * cosR, bL_y = by + 12.0f * sinR;
      const float bR_x = bx + 12.0f * cosR, bR_y = by - 12.0f * sinR;
      spr.drawLine((int16_t)bL_x, (int16_t)bL_y - tileY, (int16_t)tipX, (int16_t)tipY - tileY, COL_RED);
      spr.drawLine((int16_t)bR_x, (int16_t)bR_y - tileY, (int16_t)tipX, (int16_t)tipY - tileY, COL_RED);
      spr.drawLine((int16_t)bL_x, (int16_t)bL_y - tileY + 1, (int16_t)tipX, (int16_t)tipY - tileY + 1, COL_RED);
      spr.drawLine((int16_t)bR_x, (int16_t)bR_y - tileY + 1, (int16_t)tipX, (int16_t)tipY - tileY + 1, COL_RED);
    }
  }

  spr.clearClipRect();
}

// 7.3 Arco superior de Roll e ponteiro triangular (Sky Pointer + Level-Lock)
static void drawRollArcTile(LGFX_Sprite& spr, int16_t tileY, const FlightState& st) {
  static constexpr int16_t ARC_R = 78;
  if (tileY > 128 || tileY + TILE_H < 60) return;

  int16_t prevX = 0, prevY = 0;
  for (int deg = -60; deg <= 60; deg += 5) {
    float rad = (float)deg * DEG2RAD;
    int16_t px = CX + (int16_t)lroundf(sinf(rad) * ARC_R);
    int16_t py = CY - (int16_t)lroundf(cosf(rad) * ARC_R);
    if (deg > -60) {
      spr.drawLine(prevX, prevY - tileY, px, py - tileY, COL_WHITE);
    }
    prevX = px;
    prevY = py;
  }

  static const int8_t rollTicks[] = {-60, -45, -30, -20, -10, 10, 20, 30, 45, 60};
  for (int8_t deg : rollTicks) {
    float rad = (float)deg * DEG2RAD;
    float s = sinf(rad), c = cosf(rad);
    bool bold = (abs(deg) == 30 || abs(deg) == 60);
    int16_t len = bold ? 8 : (abs(deg) == 45 ? 6 : 4);
    int16_t x0 = CX + (int16_t)lroundf(s * ARC_R);
    int16_t y0 = CY - (int16_t)lroundf(c * ARC_R);
    int16_t x1 = CX + (int16_t)lroundf(s * (ARC_R + len));
    int16_t y1 = CY - (int16_t)lroundf(c * (ARC_R + len));
    spr.drawLine(x0, y0 - tileY, x1, y1 - tileY, COL_WHITE);
    if (bold) {
      spr.drawLine(x0 + 1, y0 - tileY, x1 + 1, y1 - tileY, COL_WHITE);
    }
  }

  // Marcador fixo de 0 deg em verde quando asas niveladas (|roll| <= 1.2 deg)
  const bool wingsLevel = (fabsf(st.rollDeg) <= 1.2f);
  const int16_t topY = CY - ARC_R;
  spr.fillTriangle(CX, topY - tileY,
                   CX - 5, topY - 8 - tileY,
                   CX + 5, topY - 8 - tileY, wingsLevel ? COL_GREEN : COL_WHITE);
  spr.drawTriangle(CX, topY - tileY,
                   CX - 5, topY - 8 - tileY,
                   CX + 5, topY - 8 - tileY, COL_BLACK);

  float clampedRoll = clampf(st.rollDeg, -60.0f, 60.0f);
  float ptrRad      = -clampedRoll * DEG2RAD;
  float ps = sinf(ptrRad), pc = cosf(ptrRad);

  const uint16_t ptrCol = (fabsf(st.rollDeg) > 45.0f) ? COL_AMBER : COL_YELLOW;
  const float tipR  = (float)(ARC_R - 2);
  const float baseR = (float)(ARC_R - 11);

  int16_t tx  = CX + (int16_t)lroundf(ps * tipR);
  int16_t ty  = CY - (int16_t)lroundf(pc * tipR);
  int16_t bx  = CX + (int16_t)lroundf(ps * baseR);
  int16_t by  = CY - (int16_t)lroundf(pc * baseR);
  int16_t ux  = (int16_t)lroundf(pc * 5.0f);
  int16_t uy  = (int16_t)lroundf(ps * 5.0f);

  spr.fillTriangle(tx, ty - tileY,
                   bx - ux, by - uy - tileY,
                   bx + ux, by + uy - tileY, ptrCol);
  spr.drawTriangle(tx, ty - tileY,
                   bx - ux, by - uy - tileY,
                   bx + ux, by + uy - tileY, COL_BLACK);
}

// 7.4 Simbolo fixo da aeronave (estilo delta chevron + Level-Lock)
static void drawAircraftSymbolTile(LGFX_Sprite& spr, int16_t tileY, const FlightState& st) {
  if (tileY > CY + 16 || tileY + TILE_H < CY - 6) return;

  const int16_t cyL = CY - tileY;
  const bool deadLevel = (fabsf(st.rollDeg) <= 1.2f && fabsf(st.pitchDeg) <= 1.2f);

  spr.fillTriangle(CX, cyL, CX - 32, cyL + 12, CX - 18, cyL + 12, COL_YELLOW);
  spr.drawTriangle(CX, cyL, CX - 32, cyL + 12, CX - 18, cyL + 12, COL_BLACK);

  spr.fillTriangle(CX, cyL, CX + 32, cyL + 12, CX + 18, cyL + 12, COL_YELLOW);
  spr.drawTriangle(CX, cyL, CX + 32, cyL + 12, CX + 18, cyL + 12, COL_BLACK);

  // Ponto central (boresight): verde quando nivelado em Roll e Pitch
  spr.fillRect(CX - 2, cyL - 2, 5, 5, COL_BLACK);
  spr.fillRect(CX - 1, cyL - 1, 3, 3, deadLevel ? COL_GREEN : COL_YELLOW);

  // Referencias laterais das asas
  spr.fillRect(CX - 68, cyL - 2, 20, 5, COL_BLACK);
  spr.fillRect(CX - 67, cyL - 1, 18, 3, COL_YELLOW);

  spr.fillRect(CX + 48, cyL - 2, 20, 5, COL_BLACK);
  spr.fillRect(CX + 49, cyL - 1, 18, 3, COL_YELLOW);
}

// 7.5 Indicador de derrapagem (Slip / Skid)
static void drawSlipSkidTile(LGFX_Sprite& spr, int16_t tileY, const FlightState& st) {
  static constexpr int16_t TUBE_Y = 238;
  static constexpr int16_t TUBE_H = 18;
  static constexpr int16_t TUBE_W = 116;
  static constexpr int16_t TUBE_X = CX - TUBE_W / 2;

  if (tileY + TILE_H <= TUBE_Y - 1 || tileY > TUBE_Y + TUBE_H + 1) return;

  const int16_t ly = TUBE_Y - tileY;
  spr.fillRoundRect(TUBE_X, ly, TUBE_W, TUBE_H, 8, COL_BOX_BG);
  spr.drawRoundRect(TUBE_X, ly, TUBE_W, TUBE_H, 8, COL_LIGHT_GRAY);
  spr.drawFastHLine(TUBE_X + 10, ly + 2, TUBE_W - 20, COL_DARK_GRAY);

  float normSlip = clampf(st.slipG / 0.35f, -1.0f, 1.0f);
  int16_t ballX  = CX + (int16_t)lroundf(normSlip * 46.0f);
  int16_t ballY  = ly + TUBE_H / 2;

  spr.fillCircle(ballX, ballY, 6, COL_WHITE);
  spr.drawCircle(ballX, ballY, 6, COL_DARK_GRAY);
  spr.fillCircle(ballX - 2, ballY - 2, 2, COL_CYAN);

  spr.fillRect(CX - 9, ly + 1, 2, TUBE_H - 2, COL_GOLD);
  spr.fillRect(CX + 8, ly + 1, 2, TUBE_H - 2, COL_GOLD);
}

// 7.6 Fita superior de Heading e barra de Rate-of-Turn
static void drawHeadingTapeTile(LGFX_Sprite& spr, int16_t tileY, const FlightState& st) {
  if (tileY >= HDG_BAR_H) return;

  const int16_t hVis = i16min(TILE_H, (int16_t)(HDG_BAR_H - tileY));
  spr.fillRect(0, 0, SCREEN_W, hVis, COL_PANEL_BG);

  spr.drawFastHLine(0, 31 - tileY, SCREEN_W, COL_DARK_GRAY);
  spr.drawFastHLine(0, HDG_BAR_H - 1 - tileY, SCREEN_W, COL_PANEL_LINE);

  // Fita de Heading (y = 0..30)
  if (tileY < 31) {
    spr.setClipRect(2, 0, SCREEN_W - 4, i16min(TILE_H, (int16_t)(31 - tileY)));

    static constexpr float PX_PER_HDG_DEG = 2.2f;
    const int hdgBase = ((int)floorf(st.headingDeg / 5.0f)) * 5;

    spr.setFont(&fonts::Font0);
    spr.setTextSize(1);
    spr.setTextDatum(lgfx::middle_center);

    for (int offset = -60; offset <= 60; offset += 5) {
      int degMark = hdgBase + offset;
      float delta = (float)degMark - st.headingDeg;
      int16_t x   = CX + (int16_t)lroundf(delta * PX_PER_HDG_DEG);
      if (x < -12 || x > SCREEN_W + 12) continue;

      int normDeg = ((degMark % 360) + 360) % 360;
      bool major  = (normDeg % 10 == 0);

      int16_t tickTop = major ? 24 : 27;
      spr.drawFastVLine(x, tickTop - tileY, 31 - tickTop,
                        major ? COL_WHITE : COL_PANEL_LINE);

      if (normDeg % 30 == 0) {
        char lbl[5];
        bool cardinal = (normDeg % 90 == 0);
        if      (normDeg == 0)   strcpy(lbl, "N");
        else if (normDeg == 90)  strcpy(lbl, "E");
        else if (normDeg == 180) strcpy(lbl, "S");
        else if (normDeg == 270) strcpy(lbl, "W");
        else snprintf(lbl, sizeof(lbl), "%02d", normDeg / 10);
        spr.setTextColor(cardinal ? COL_GOLD : COL_WHITE);
        spr.drawString(lbl, x, 13 - tileY);
      }
    }

    spr.fillRect(CX - 25, 2 - tileY, 50, 20, COL_BOX_BG);
    spr.drawRect(CX - 25, 2 - tileY, 50, 20, COL_CYAN);

    int hdgInt = ((int)lroundf(st.headingDeg)) % 360;
    char hdgBuf[6];
    snprintf(hdgBuf, sizeof(hdgBuf), "%03d", hdgInt);
    spr.setFont(&fonts::Font2);
    spr.setTextSize(1);
    spr.setTextColor(COL_WHITE);
    spr.drawString(hdgBuf, CX, 12 - tileY);

    spr.fillTriangle(CX, 28 - tileY, CX - 4, 22 - tileY, CX + 4, 22 - tileY, COL_YELLOW);
    spr.clearClipRect();
  }

  // Barra de taxa de guinada / Rate-of-Turn (y = 32..36)
  if (tileY + TILE_H > 32 && tileY < 37) {
    spr.fillRect(0, 32 - tileY, SCREEN_W, 5, COL_BOX_BG);

    spr.drawFastVLine(CX,      32 - tileY, 5, COL_WHITE);
    spr.drawFastVLine(CX - 42, 32 - tileY, 5, COL_PANEL_LINE);
    spr.drawFastVLine(CX + 42, 32 - tileY, 5, COL_PANEL_LINE);
    spr.drawFastVLine(CX - 84, 32 - tileY, 5, COL_PANEL_LINE);
    spr.drawFastVLine(CX + 84, 32 - tileY, 5, COL_PANEL_LINE);

    // Escala: +/- 60 deg/s -> +/- 96 px
    float clampedRate = clampf(st.yawRateDps, -60.0f, 60.0f);
    if (fabsf(clampedRate) > 1.2f) {
      int16_t barLen = (int16_t)lroundf((fabsf(clampedRate) / 60.0f) * 96.0f);
      if (barLen > 0) {
        int16_t bx = (clampedRate > 0.0f) ? (CX + 1) : (CX - barLen);
        spr.fillRect(bx, 33 - tileY, barLen, 3, COL_MAGENTA);
      }
    }
  }
}

// 7.7 Caixas HUD compactas nos cantos superiores (G-LD e TEMP C)
static void drawCornerReadoutsTile(LGFX_Sprite& spr, int16_t tileY, const FlightState& st) {
  static constexpr int16_t BOX_Y = 42;
  static constexpr int16_t BOX_W = 50;
  static constexpr int16_t BOX_H = 30;
  static constexpr int16_t L_X   = 4;
  static constexpr int16_t R_X   = SCREEN_W - 4 - BOX_W;

  if (tileY + TILE_H <= BOX_Y || tileY >= BOX_Y + BOX_H) return;

  const uint16_t gCol = (st.gLoad > 3.0f || st.gLoad < 0.0f) ? COL_RED :
                        ((st.gLoad > 2.0f || st.gLoad < 0.5f) ? COL_AMBER : COL_GREEN);
  const uint16_t tCol = (st.tempC > 60.0f) ? COL_RED :
                        ((st.tempC > 48.0f) ? COL_AMBER : COL_CYAN);

  spr.fillRoundRect(L_X, BOX_Y - tileY, BOX_W, BOX_H, 3, COL_BOX_BG);
  spr.drawRoundRect(L_X, BOX_Y - tileY, BOX_W, BOX_H, 3, COL_PANEL_LINE);
  spr.drawFastHLine(L_X + 2, BOX_Y + 1 - tileY, BOX_W - 4, gCol);

  spr.fillRoundRect(R_X, BOX_Y - tileY, BOX_W, BOX_H, 3, COL_BOX_BG);
  spr.drawRoundRect(R_X, BOX_Y - tileY, BOX_W, BOX_H, 3, COL_PANEL_LINE);
  spr.drawFastHLine(R_X + 2, BOX_Y + 1 - tileY, BOX_W - 4, tCol);

  spr.setFont(&fonts::Font0);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);
  spr.setTextColor(COL_CYAN);
  spr.drawString("G-LD",   L_X + BOX_W / 2, BOX_Y + 8 - tileY);
  spr.drawString("TEMP C", R_X + BOX_W / 2, BOX_Y + 8 - tileY);

  char valBuf[10];
  spr.setFont(&fonts::Font2);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);

  snprintf(valBuf, sizeof(valBuf), "%+.1f", st.gLoad);
  spr.setTextColor(gCol);
  spr.drawString(valBuf, L_X + BOX_W / 2, BOX_Y + 21 - tileY);

  snprintf(valBuf, sizeof(valBuf), "%.1f", st.tempC);
  spr.setTextColor(tCol);
  spr.drawString(valBuf, R_X + BOX_W / 2, BOX_Y + 21 - tileY);
}

// 7.8 Barra inferior de telemetria digital e indicadores de status
static void drawBottomBarTile(LGFX_Sprite& spr, int16_t tileY,
                              const FlightState& st, int fpsDisplay) {
  if (tileY + TILE_H <= BOT_BAR_Y) return;

  const int16_t yStart = i16max(0, (int16_t)(BOT_BAR_Y - tileY));
  spr.fillRect(0, yStart, SCREEN_W, TILE_H - yStart, COL_PANEL_BG);
  spr.drawFastHLine(0, BOT_BAR_Y - tileY, SCREEN_W, COL_PANEL_LINE);

  const int16_t r1Y = 268;
  const int16_t r1H = 26;
  const bool highRoll  = (fabsf(st.rollDeg)  > 45.0f);
  const bool highPitch = (fabsf(st.pitchDeg) > 30.0f);

  spr.fillRect(5, r1Y - tileY, 112, r1H, COL_BOX_BG);
  spr.drawRect(5, r1Y - tileY, 112, r1H, COL_PANEL_LINE);
  spr.drawFastHLine(6, r1Y + 1 - tileY, 110, highRoll ? COL_AMBER : COL_CYAN);

  spr.fillRect(123, r1Y - tileY, 112, r1H, COL_BOX_BG);
  spr.drawRect(123, r1Y - tileY, 112, r1H, COL_PANEL_LINE);
  spr.drawFastHLine(124, r1Y + 1 - tileY, 110, highPitch ? COL_AMBER : COL_CYAN);

  spr.setFont(&fonts::Font0);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);
  spr.setTextColor(COL_CYAN);
  spr.drawString("ROLL", 24,  r1Y + 14 - tileY);
  spr.drawString("PTCH", 142, r1Y + 14 - tileY);

  char buf[16];
  spr.setFont(&fonts::Font2);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);

  snprintf(buf, sizeof(buf), "%+5.1f", st.rollDeg);
  spr.setTextColor(highRoll ? COL_AMBER : COL_WHITE);
  spr.drawString(buf, 80, r1Y + 14 - tileY);

  snprintf(buf, sizeof(buf), "%+5.1f", st.pitchDeg);
  spr.setTextColor(highPitch ? COL_AMBER : COL_WHITE);
  spr.drawString(buf, 198, r1Y + 14 - tileY);

  const int16_t r2Y = 299;
  const int16_t r2H = 16;
  spr.setFont(&fonts::Font0);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);

  // Status AHRS / Rejeicao centripeta
  spr.fillRoundRect(5, r2Y - tileY, 74, r2H, 3, st.centripetalRej ? COL_AMBER : COL_DARK_GRAY);
  spr.drawRoundRect(5, r2Y - tileY, 74, r2H, 3, st.centripetalRej ? COL_YELLOW : COL_PANEL_LINE);
  spr.setTextColor(st.centripetalRej ? COL_BLACK : COL_GREEN);
  spr.drawString(st.centripetalRej ? "CENTR REJ" : "AHRS OK", 42, r2Y + 8 - tileY);

  // Estado da calibracao
  const char* calLbl = "NO CAL";
  uint16_t calBg = COL_RED, calFg = COL_WHITE;
  if (st.calStatus == 3) {
    calLbl = "TCAL OK";  calBg = COL_DARK_GRAY; calFg = COL_GREEN;
  } else if (st.calStatus == 2) {
    calLbl = "CAL T1";   calBg = COL_DARK_GRAY; calFg = COL_CYAN;
  } else if (st.calStatus == 1) {
    calLbl = "AUTO CAL"; calBg = COL_DARK_GRAY; calFg = COL_GREEN;
  }
  spr.fillRoundRect(83, r2Y - tileY, 74, r2H, 3, calBg);
  spr.drawRoundRect(83, r2Y - tileY, 74, r2H, 3, COL_PANEL_LINE);
  spr.setTextColor(calFg);
  spr.drawString(calLbl, 120, r2Y + 8 - tileY);

  // Orientacao (H/V) e FPS medido
  spr.fillRoundRect(161, r2Y - tileY, 74, r2H, 3, COL_DARK_GRAY);
  spr.drawRoundRect(161, r2Y - tileY, 74, r2H, 3, COL_PANEL_LINE);
  snprintf(buf, sizeof(buf), "%c|%2d FPS", (BOARD_ORIENTATION == 0) ? 'H' : 'V', fpsDisplay);
  spr.setTextColor(COL_CYAN);
  spr.drawString(buf, 198, r2Y + 8 - tileY);
}

// 7.9 Banners de alerta e barra de progresso de calibracao
static void drawOverlayBannersTile(LGFX_Sprite& spr, int16_t tileY, const FlightState& st) {
  if (st.sensorOk && st.calActiveMode == 0) return;

  static constexpr int16_t BAN_W = 168;
  static constexpr int16_t BAN_X = CX - BAN_W / 2;
  static constexpr int16_t BAN_Y = 102;
  static constexpr int16_t BAN_H = 34;
  if (tileY + TILE_H <= BAN_Y || tileY > BAN_Y + BAN_H) return;

  uint16_t accentCol = !st.sensorOk ? COL_RED : ((st.calActiveMode == 3) ? COL_CYAN : COL_AMBER);

  spr.fillRoundRect(BAN_X, BAN_Y - tileY, BAN_W, BAN_H, 4, COL_BOX_BG);
  spr.drawRoundRect(BAN_X, BAN_Y - tileY, BAN_W, BAN_H, 4, accentCol);
  spr.setFont(&fonts::Font0);
  spr.setTextSize(1);
  spr.setTextDatum(lgfx::middle_center);

  if (!st.sensorOk) {
    spr.setTextColor(COL_RED);
    spr.drawString("MPU6050 OFFLINE", CX, BAN_Y + 12 - tileY);
    spr.setTextColor(COL_LIGHT_GRAY);
    spr.drawString("VERIFIQUE I2C", CX, BAN_Y + 24 - tileY);
  } else {
    char msg[28];
    if (st.calActiveMode == 3) {
      snprintf(msg, sizeof(msg), "AUTO-CAL [%c] %u%%",
               (BOARD_ORIENTATION == 0) ? 'H' : 'V', st.calProgressPct);
    } else {
      snprintf(msg, sizeof(msg), "CAL T%u: %u%% (IMOVEL)",
               st.calActiveMode, st.calProgressPct);
    }
    spr.setTextColor(accentCol);
    spr.drawString(msg, CX, BAN_Y + 11 - tileY);

    const int16_t pbX = BAN_X + 10;
    const int16_t pbW = BAN_W - 20;
    const int16_t pbY = BAN_Y + 21 - tileY;
    spr.fillRect(pbX, pbY, pbW, 6, COL_DARK_GRAY);
    spr.drawRect(pbX, pbY, pbW, 6, COL_PANEL_LINE);
    int16_t fillW = (int16_t)(((int32_t)(pbW - 2) * st.calProgressPct) / 100);
    if (fillW > 0) {
      spr.fillRect(pbX + 1, pbY + 1, fillW, 4, accentCol);
    }
  }
}

static void renderTile(LGFX_Sprite& spr, int16_t tileY,
                       const FlightState& st, const FramePrecomp& pc) {
  drawHorizonTile(spr, tileY, pc);
  drawPitchLadderTile(spr, tileY, st, pc);
  drawRollArcTile(spr, tileY, st);
  drawAircraftSymbolTile(spr, tileY, st);
  drawSlipSkidTile(spr, tileY, st);
  drawHeadingTapeTile(spr, tileY, st);
  drawCornerReadoutsTile(spr, tileY, st);
  drawBottomBarTile(spr, tileY, st, pc.fpsDisplay);
  drawOverlayBannersTile(spr, tileY, st);
}

static void displayTask(void* param) {
  (void)param;

  initColorLuts();

  tft.init();
  tft.setRotation(TFT_ROTATION);
  tft.setBrightness(230);
  tft.setColorDepth(16);
  tft.fillScreen(COL_BLACK);

  for (int i = 0; i < 2; ++i) {
    tileBuf[i].setPsram(false);
    tileBuf[i].setColorDepth(lgfx::rgb565_2Byte);
    if (!tileBuf[i].createSprite(SCREEN_W, TILE_H)) {
      Serial.printf("[ERRO] Falha ao alocar tileBuf[%d] na DRAM.\n", i);
      vTaskDelete(nullptr);
    }
  }

  uint32_t frameCounter = 0;
  int64_t  fpsTimerUs   = esp_timer_get_time();
  int      fpsMeasured  = 60;
  int      bufIdx       = 0;

  for (;;) {
    int64_t frameStartUs = esp_timer_get_time();

    FlightState st;
    taskENTER_CRITICAL(&g_stateMux);
    st = g_flightState;
    taskEXIT_CRITICAL(&g_stateMux);

    FramePrecomp pc;
    const float rollRad = st.rollDeg * DEG2RAD;
    pc.sinR       = sinf(rollRad);
    pc.cosR       = cosf(rollRad);
    pc.pitchPx    = st.pitchDeg * PX_PER_DEG;
    pc.sinFp      = (int32_t)lroundf(pc.sinR    * 4096.0f);
    pc.cosFp      = (int32_t)lroundf(pc.cosR    * 4096.0f);
    pc.pitchFp    = (int32_t)lroundf(pc.pitchPx * 4096.0f);
    pc.fpsDisplay = fpsMeasured;

    tft.startWrite();
    for (int16_t t = 0; t < NUM_TILES; ++t) {
      const int16_t tileY = t * TILE_H;
      LGFX_Sprite& spr = tileBuf[bufIdx];

      renderTile(spr, tileY, st, pc);

      tft.pushImageDMA(0, tileY, SCREEN_W, TILE_H, (lgfx::swap565_t*)spr.getBuffer());
      bufIdx ^= 1;
    }
    tft.waitDMA();
    tft.endWrite();

    frameCounter++;
    int64_t nowUs = esp_timer_get_time();
    if (nowUs - fpsTimerUs >= 1000000LL) {
      fpsMeasured  = (int)frameCounter;
      frameCounter = 0;
      fpsTimerUs   = nowUs;
    }

    // Cede CPU ao FreeRTOS para manter Serial/loop responsivos
    int64_t elapsedUs = nowUs - frameStartUs;
    if (elapsedUs < 15600LL) {
      TickType_t waitTicks = pdMS_TO_TICKS((uint32_t)((16600LL - elapsedUs) / 1000LL));
      vTaskDelay(waitTicks > 0 ? waitTicks : 1);
    } else {
      vTaskDelay(1);
    }
  }
}

// ============================================================================
// 8. INTERFACE SERIAL DE COMANDOS
// ============================================================================
static void processSerialCommands() {
  static char rxBuf[48];
  static uint8_t rxIdx = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';

        char* s = rxBuf;
        while (*s == ' ' || *s == '\t') s++;
        size_t len = strlen(s);
        while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t')) {
          s[--len] = '\0';
        }

        if (len > 0) {
          for (size_t i = 0; i < len; ++i) {
            if (s[i] >= 'a' && s[i] <= 'z') s[i] -= 32;
          }

          Serial.printf("[RX] Comando: %s\n", s);
          if      (strcmp(s, "CAL_T1")     == 0) g_pendingCmd = CAL_REQ_T1;
          else if (strcmp(s, "CAL_T2")     == 0) g_pendingCmd = CAL_REQ_T2;
          else if (strcmp(s, "CAL_RESET")  == 0) g_pendingCmd = CAL_REQ_RESET;
          else if (strcmp(s, "ZERO_HDG")   == 0) g_pendingCmd = CAL_REQ_ZERO_HDG;
          else if (strcmp(s, "RECAL")      == 0) g_pendingCmd = CAL_REQ_RECAL;
          else if (strcmp(s, "RESET_G")    == 0) {
            g_resetGMaxReq = true;
            Serial.println(F("[EFIS] Picos Min/Max de forca G resetados."));
          }
          else if (strcmp(s, "CAL_STATUS") == 0) printThermalStatus();
          else {
            Serial.printf("[CMD] Comando desconhecido: '%s'\n", s);
            Serial.println(F("Disponiveis: RECAL | CAL_T1 | CAL_T2 | CAL_STATUS | CAL_RESET | ZERO_HDG | RESET_G"));
          }
        }
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }
}

// ============================================================================
// 9. SETUP E LOOP PRINCIPAL
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(350);

  Serial.println(F("\n========================================================"));
  Serial.printf(" ESP32 EFIS / PFD v7 (%s) - 200Hz | 60FPS\n",
                (BOARD_ORIENTATION == 0) ? "HORIZONTAL" : "VERTICAL");
  Serial.println(F("========================================================"));

  loadThermalCal();

  // Core 0: Aquisicao I2C, calibracao, compensacao termica e Mahony (prioridade 3)
  xTaskCreatePinnedToCore(ahrsTask,    "AHRS_200Hz", 4096, nullptr, 3, nullptr, 0);

  // Core 1: Renderizacao EFIS em tiles DMA (prioridade 1)
  xTaskCreatePinnedToCore(displayTask, "EFIS_60FPS", 6144, nullptr, 1, nullptr, 1);
}

void loop() {
  processSerialCommands();
  vTaskDelay(pdMS_TO_TICKS(15));
}