// Startup display selection: PB5/PB4 use INPUT_PULLUP and are sampled once.
// 00 selects the -40..+14 dB display with sum and difference meters.
// 01 selects the -30..+14 dB display.
// 10 selects the -30..+14 dB display with a simplified linear-value scale.
// 11 selects debug mode with the -40..+14 dB display and sum/difference.
#include "Arduino.h"
#include "ili_driver.h"
#include <SPI.h>
#include <string.h>
#include <math.h>
#define VERSION "0.2"
#define SAMPLES_PER_BLOCK 120
#define TOTAL_BUF_LEN (SAMPLES_PER_BLOCK * 2)
#define BLOCKS_PER_DISPLAY 64
#define TOTAL_SAMPLES (SAMPLES_PER_BLOCK * BLOCKS_PER_DISPLAY) // 7,680 samples
#define AUDIO_SAMPLE_RATE_HZ 192000UL
#define FREQUENCY_CROSSING_HYSTERESIS 8
#define FREQUENCY_STALE_WINDOWS 4
#define DEBUG_STATS_FRAMES 10
#define REL_BUTTON_PIN PB12
#define DEBUG_STATS_Y 154
#define DEBUG_METRICS_Y 216
#define DEBUG_L_R_HEIGHT 0
#define DEBUG_S_D_HEIGHT 80
#define DEBUG_BLOCK_ROW2_OFF 28
#define RMS_MILLIVOLTS_PER_ADC_COUNT 1.0
#define RMS_REFERENCE_MILLIVOLTS 300.0
// turn off display if the audio is silent for this many seconds
#define DISPLAY_OFF_SILENCE_SECONDS 300
#define AUDIO_FRAMES_PER_SECOND 25
#define FREQUENCY_WINDOW_FRAMES AUDIO_FRAMES_PER_SECOND
#define AUDIO_FRAMES_REQUIRED 20

// ==========================================================
// PARAMETERIZED BALLISTICS & INTERACTION TUNING REGISTER MAP
// ==========================================================
// Base display execution cadence: 25Hz (1 Frame = 40ms)
// Block (ISR) cadence: 120 samples @ 192kHz = 625us per block

// Hardware IO Bindings
#define AUDIO_IN_L_PIN PA0    // Mapped directly to ADC1 Master
#define AUDIO_IN_R_PIN PA1    // Mapped directly to ADC2 Slave
#define LCD_BACKLIGHT_PIN PA8 // Drives the LCD backlight: HIGH on, LOW off
// Startup display selection: PB5/PB4 use INPUT_PULLUP and are sampled once.
#define DISPLAY_SELECT_PB5 PB5
#define DISPLAY_SELECT_PB4 PB4

// Peak decay is applied once per 120-sample DMA block.
#define PEAK_HOLD_SECONDS 0.0f // time peak holds before decay starts; 0.0f = pure PPM spec (no hold)
#define PEAK_FALL_MS 4590      // IEC 60268-10 Type I: 20dB/1.7s, scaled to 54dB
#define PK_DECAY_FRAC_BITS 16
const int32_t CONFIG_PK_DECAY_STEP_FRAC =
    (int32_t)(((int64_t)54 * 1000 * (1 << PK_DECAY_FRAC_BITS) +
               ((int64_t)PEAK_FALL_MS * BLOCKS_PER_DISPLAY *
                AUDIO_FRAMES_PER_SECOND) / 2) /
              ((int64_t)PEAK_FALL_MS * BLOCKS_PER_DISPLAY *
               AUDIO_FRAMES_PER_SECOND));

volatile int32_t pk_decay_accum_ch0 = 0;
volatile int32_t pk_decay_accum_ch1 = 0;
volatile int32_t pk_decay_accum_sum = 0;
volatile int32_t pk_decay_accum_diff = 0;

const uint32_t CONFIG_PK_HOLD_BLOCKS =
    (uint32_t)(PEAK_HOLD_SECONDS * BLOCKS_PER_DISPLAY * AUDIO_FRAMES_PER_SECOND + 0.5f);

// Two-stage average-rectified detector: reaches 99% in about 300ms at 625us per block.
#define VU_RECTIFIED_ALPHA_Q16 899
#define VU_RECTIFIED_FRAC_BITS 8
#define VU_RECTIFIED_TO_PEAK_Q12 6434

// ==========================================================
// SCREEN LAYOUT — move a whole block by changing ONE number
// ==========================================================
#define L_R_HEIGHT 30
#define S_D_HEIGHT 120
#define NEW_L_BAR_Y 80
#define NEW_R_BAR_Y 103
#define NEW_METRICS_Y 195

#define BLOCK_TOP_LABEL_OFF 0
#define BLOCK_TOP_LINE_OFF 14
#define BLOCK_TOP_TICK_OFF 11
#define BLOCK_ROW1_OFF 18
#define BLOCK_ROW2_OFF 32
#define BLOCK_BOTTOM_LABEL_OFF 51
#define BLOCK_BOTTOM_LINE_OFF 44
#define BLOCK_BOTTOM_TICK_OFF 45
#define BLOCK_HEADER_OFF 61

// Hardware Peripheral Buffers & Status Registers
volatile uint32_t adc_dma_buffer[TOTAL_BUF_LEN];

// silence detector
static bool last_frame_was_silent = false;

// High-Precision Fixed-Point DC Center Tracking Estimators (Scaled by 64 via << 6)
uint32_t dc_accum_ch0 = 131072; // Initialized to midscale 2048 * 64
uint32_t dc_accum_ch1 = 131072;

struct FrequencyFrameMetrics
{
  uint32_t crossing_count;
  uint32_t first_sample_index;
  uint32_t last_sample_index;
  uint16_t first_sample_fraction_q16;
  uint16_t last_sample_fraction_q16;
};

struct DmaFrequencyMetrics
{
  uint32_t crossing_count;
  uint32_t first_sample_index;
  uint32_t last_sample_index;
  uint32_t first_sample_pair;
  uint32_t last_sample_pair;
};

struct FrameMetrics
{
  uint64_t sum_squares_ch0;
  uint64_t sum_squares_ch1;
  uint32_t max_peak_ch0;
  uint32_t max_peak_ch1;
  uint32_t sequence;
  DmaFrequencyMetrics frequency_ch0;
  DmaFrequencyMetrics frequency_ch1;
};

volatile FrameMetrics metric_buffers[2] = {};
volatile uint8_t active_metrics_index = 0;
volatile uint8_t ready_metrics_index = 0;
volatile bool frame_metrics_ready = false;
static uint32_t completed_frame_sequence = 0;
static uint32_t audio_sample_index = 0;
static int32_t previous_ac_ch0 = 0;
static int32_t previous_ac_ch1 = 0;
static bool frequency_crossing_armed_ch0 = false;
static bool frequency_crossing_armed_ch1 = false;

struct DebugAudioChannelStats
{
  int32_t rms_millivolts_hundredths;
  int32_t db_hundredths;
  int32_t peak_millivolts;
  int32_t peak_to_peak_millivolts;
  int32_t crest_factor_hundredths;
  int32_t frequency_hundredths;
  bool signal_valid;
  bool frequency_valid;
};

struct DebugAudioStats
{
  DebugAudioChannelStats left;
  DebugAudioChannelStats right;
};

static DebugAudioStats latest_debug_stats = {};
static DebugAudioStats rel_reference_stats = {};
static int16_t latest_sum_db = VU_DB_SILENCE;
static int16_t latest_difference_db = VU_DB_SILENCE;
static bool latest_debug_stats_valid = false;
static bool over_range_warning_visible = false;
static bool rel_mode_enabled = false;
static bool debug_stats_dirty = false;
static bool rel_button_last_high = true;
static bool rel_button_stable_high = true;
static uint32_t rel_button_changed_at_ms = 0;

// Cascaded low-pass stages emulate the inertia of a mechanical VU movement.
uint32_t vu_rectified_stage1_ch0_q8 = 0;
uint32_t vu_rectified_stage1_ch1_q8 = 0;
uint32_t vu_rectified_stage1_sum_q8 = 0;
uint32_t vu_rectified_stage1_diff_q8 = 0;
uint32_t vu_rectified_stage2_ch0_q8 = 0;
uint32_t vu_rectified_stage2_ch1_q8 = 0;
uint32_t vu_rectified_stage2_sum_q8 = 0;
uint32_t vu_rectified_stage2_diff_q8 = 0;

// Active decibel storage values for loop persistence
volatile int16_t pk_db_ch0 = VU_DB_SILENCE;
volatile int16_t pk_db_ch1 = VU_DB_SILENCE;
volatile int16_t pk_db_sum = VU_DB_SILENCE;
volatile int16_t pk_db_diff = VU_DB_SILENCE;
volatile bool pk_mask_ch0 = true;
volatile bool pk_mask_ch1 = true;
volatile bool pk_mask_sum = true;
volatile bool pk_mask_diff = true;
volatile uint32_t pk_hold_blocks_ch0 = 0;
volatile uint32_t pk_hold_blocks_ch1 = 0;
volatile uint32_t pk_hold_blocks_sum = 0;
volatile uint32_t pk_hold_blocks_diff = 0;
uint32_t frame_block_counter = 0;

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;
TIM_HandleTypeDef htim3;

#define COLOR_RED 0xF800
#define COLOR_YELLOW 0xFFE0
#define COLOR_BLUE 0x001F

static bool new_display_mode = false;
static bool simple_scale_mode = false;
static bool debug_info_mode = false;

extern "C" void DMA1_Channel1_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_adc1);
}

static void draw_scale(int label_y, int line_y, int tick_start_y)
{
  static const int label_x[] = {18, 68, 118, 168, 199, 209, 225, 240, 250, 272};
  static const int tick_x[] = {27, 77, 127, 177, 201, 211, 227, 242, 252, 277};
  static const char *labels[] = {"-40", "-30", "-20", "-10", "5", "3", "0", "3", "5", "10"};
  static const uint16_t colors[] = {
      COLOR_YELLOW, COLOR_YELLOW, COLOR_YELLOW, COLOR_YELLOW,
      COLOR_YELLOW, COLOR_YELLOW, COLOR_RED, COLOR_YELLOW,
      COLOR_YELLOW, COLOR_RED};

  draw_horizontal_line(25, 219, line_y, COLOR_YELLOW);
  draw_horizontal_line(220, 234, line_y, COLOR_RED);
  draw_horizontal_line(235, 269, line_y, COLOR_YELLOW);
  draw_horizontal_line(270, 299, line_y, COLOR_RED);

  for (int index = 0; index < 10; index++)
  {
    ili_drawString(label_x[index], label_y, labels[index], colors[index]);
    draw_vertical_line(tick_x[index], tick_start_y, tick_start_y + 2, colors[index]);
  }
}

static void draw_new_scale(int top_label_y, int line_y, int tick_start_y,
                           bool ticks_above_line)
{
  draw_horizontal_line(1, 210, line_y, COLOR_YELLOW);
  draw_horizontal_line(211, 224, line_y, COLOR_RED);
  draw_horizontal_line(225, 273, line_y, COLOR_YELLOW);
  draw_horizontal_line(274, 315, line_y, COLOR_RED);

  for (int value = VU_NEW_DB_FLOOR; value <= VU_DB_CEILING; value++)
  {
    const int segment = value - VU_NEW_DB_FLOOR;
    const int label_x = segment * 7 + 5;
    const int tick_x = segment * 7 + 7;
    const uint16_t color = value == 0 || value >= 9 ? COLOR_RED : COLOR_YELLOW;
    const int magnitude = value < 0 ? -value : value;
    const bool lower_label_row = ticks_above_line
        ? value % 2 == 0
        : value % 2 != 0;
    const int label_y = top_label_y + (lower_label_row ? 27 : 0) +
                        (ticks_above_line ? (value % 2 == 0 ? 6 : 8)
                                          : (value % 2 == 0 ? 2 : 0));
    if (magnitude >= 10)
    {
      const char tens[] = {static_cast<char>('0' + magnitude / 10), '\0'};
      ili_drawString(label_x, label_y, tens, color);
    }

    const char ones[] = {static_cast<char>('0' + magnitude % 10), '\0'};
    ili_drawString(label_x, label_y + 10, ones, color);

    if (ticks_above_line)
    {
      draw_vertical_line(tick_x, tick_start_y - (value % 2 != 0 ? 25 : 0),
                         tick_start_y + 2, color);
    }
    else
    {
      draw_vertical_line(tick_x, tick_start_y,
                         tick_start_y + (value % 2 != 0 ? 27 : 2), color);
    }
  }
}

static void draw_simple_scale(int top_label_y, int line_y, bool ticks_above_line)
{
  struct ScaleLabel
  {
    int db;
    const char *text;
  };
  static const ScaleLabel labels[] = {
      {-30, "0.1"}, {-27, "0.2"}, {-23, "0.5"}, {-20, "1"},
      {-17, "2"}, {-13, "5"}, {-10, "10"}, {-7, "20"},
      {-3, "50"}, {0, "100"}, {3, "200"}, {7, "500"}};

  draw_horizontal_line(1, 210, line_y, COLOR_YELLOW);
  draw_horizontal_line(211, 224, line_y, COLOR_RED);
  draw_horizontal_line(225, 273, line_y, COLOR_YELLOW);
  draw_horizontal_line(274, 315, line_y, COLOR_RED);

  for (int value = VU_NEW_DB_FLOOR; value <= VU_DB_CEILING; value++)
  {
    const int tick_x = (value - VU_NEW_DB_FLOOR) * 7 + 7;
    const uint16_t color = value == 0 || value >= 9 ? COLOR_RED : COLOR_YELLOW;
    const bool long_tick = value == -27 || value == -23 || value == -17 ||
        value == -13 || value == -7 || value == -3 || value == 3 || value == 7;
    const bool medium_tick = value == -30 || value == -20 || value == -10 || value == 0;
    const bool short_tick = value == -25 || value == -24 || value == -15 ||
        value == -14 || value == -11 || value == -5 || value == -4 ||
        value == -1 || value == 5 || value == 6;
    const int tick_length = long_tick ? 13 : (medium_tick ? 6 : (short_tick ? 3 : 0));
    const char *label = nullptr;
    for (unsigned int index = 0; index < sizeof(labels) / sizeof(labels[0]); index++)
    {
      if (labels[index].db == value)
      {
        label = labels[index].text;
        break;
      }
    }
    if (label != nullptr)
    {
      const int label_length = static_cast<int>(strlen(label));
      const int label_width = label_length * 6 - 1;
      int label_x = tick_x - label_width / 2;
      if (label_x < 0)
        label_x = 0;
      else if (label_x + label_width > 320)
        label_x = 320 - label_width;
      const int label_row = long_tick ? 0 : 1;
      const int label_y = ticks_above_line
          ? top_label_y + label_row * 10
          : top_label_y + 28 - label_row * 10;
      ili_drawString(label_x, label_y, label, color);
    }

    if (tick_length > 0)
    {
      if (ticks_above_line)
        draw_vertical_line(tick_x, line_y - tick_length + 1, line_y, color);
      else
        draw_vertical_line(tick_x, line_y, line_y + tick_length - 1, color);
    }
  }
}

static void draw_startup_splash()
{
  const char *copyright = "Bue Pill VuMeter @2026 Radu C Version " VERSION;
  const char *repository =
      "https://github.com/Express1/blue_pill_vumeter";
  const int copyright_width = static_cast<int>(strlen(copyright)) * 6 - 1;
  const int repository_width = static_cast<int>(strlen(repository)) * 6 - 1;

  ili_drawString((320 - copyright_width) / 2, 218, copyright, COLOR_YELLOW);
  ili_drawString((320 - repository_width) / 2, 230, repository, COLOR_YELLOW);
}

static void draw_new_layout(bool simple_scale)
{
  if (simple_scale)
  {
    draw_simple_scale(47, 74, true);
    draw_simple_scale(118, 125, false);
  }
  else
  {
    draw_new_scale(16, 74, 71, true);
    draw_new_scale(132, 125, 126, false);
  }
  ili_drawString(0, simple_scale ? 37 : 34, "L", COLOR_YELLOW);
  ili_drawString(0, simple_scale ? 156 : 159, "R", COLOR_YELLOW);
  const int header_y = simple_scale ? 158 : 182;
  ili_drawString(136, header_y, "VU RANGE", COLOR_YELLOW);
  ili_drawString(215, header_y, "|", COLOR_RED);
  ili_drawString(250, header_y, "PPM", COLOR_BLUE);
}

static void draw_block(int top_y, const char *row1_label, const char *row2_label,
                       int row2_offset = BLOCK_ROW2_OFF)
{
  draw_scale(top_y + BLOCK_TOP_LABEL_OFF, top_y + BLOCK_TOP_LINE_OFF, top_y + BLOCK_TOP_TICK_OFF);
  ili_drawString(7, top_y + BLOCK_ROW1_OFF, row1_label, COLOR_YELLOW);
  ili_drawString(7, top_y + row2_offset, row2_label, COLOR_YELLOW);
  draw_scale(top_y + BLOCK_BOTTOM_LABEL_OFF, top_y + BLOCK_BOTTOM_LINE_OFF, top_y + BLOCK_BOTTOM_TICK_OFF);

  int header_y = top_y + BLOCK_HEADER_OFF;
  ili_drawString(136, header_y, "VU RANGE", COLOR_YELLOW);
  ili_drawString(225, header_y, "|", COLOR_RED);
  ili_drawString(250, header_y, "PPM", COLOR_BLUE);
}

static void draw_legacy_layout()
{
  const int left_right_height =
      debug_info_mode ? DEBUG_L_R_HEIGHT : L_R_HEIGHT;
  const int sum_diff_height =
      debug_info_mode ? DEBUG_S_D_HEIGHT : S_D_HEIGHT;
  const int row2_offset =
      debug_info_mode ? DEBUG_BLOCK_ROW2_OFF : BLOCK_ROW2_OFF;
  draw_block(left_right_height, "L", "R", row2_offset);
  draw_block(sum_diff_height, "S", "D", row2_offset);
}

void setup()
{
  Serial.begin(115200);

  pinMode(DISPLAY_SELECT_PB5, INPUT_PULLUP);
  pinMode(DISPLAY_SELECT_PB4, INPUT_PULLUP);
  const bool pb5_active = digitalRead(DISPLAY_SELECT_PB5) == LOW;
  const bool pb4_active = digitalRead(DISPLAY_SELECT_PB4) == LOW;
  new_display_mode = pb5_active != pb4_active;
  simple_scale_mode = !pb5_active && pb4_active;
  debug_info_mode = !pb5_active && !pb4_active;
  if (debug_info_mode)
  {
    pinMode(REL_BUTTON_PIN, INPUT_PULLUP);
    rel_button_last_high = digitalRead(REL_BUTTON_PIN) == HIGH;
    rel_button_stable_high = rel_button_last_high;
    rel_button_changed_at_ms = millis();
  }
  ili_set_display_mode(new_display_mode);

  pinMode(LCD_BACKLIGHT_PIN, OUTPUT);
  digitalWrite(LCD_BACKLIGHT_PIN, HIGH);

  ili_init();
  setup_spi_dma();

  // 1. Clock Power Declarations
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_ADC2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

  hdma_adc1.Instance = DMA1_Channel1;
  hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
  hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
  hdma_adc1.Init.Mode = DMA_CIRCULAR;
  hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
  HAL_DMA_Init(&hdma_adc1);
  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  HAL_ADC_Init(&hadc1);

  hadc2.Instance = ADC2;
  hadc2.Init.ScanConvMode = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  HAL_ADC_Init(&hadc2);

  ADC_MultiModeTypeDef multimode = {0};
  multimode.Mode = ADC_DUALMODE_REGSIMULT;
  HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode);

  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_41CYCLES_5;
  HAL_ADC_ConfigChannel(&hadc1, &sConfig);

  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_41CYCLES_5;
  HAL_ADC_ConfigChannel(&hadc2, &sConfig);

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 374;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  HAL_TIM_Base_Init(&htim3);

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig);

  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADCEx_Calibration_Start(&hadc2);

  SET_BIT(hadc2.Instance->CR2, ADC_CR2_DMA);
  __HAL_ADC_ENABLE(&hadc2);
  HAL_ADC_Start(&hadc2);

  HAL_ADCEx_MultiModeStart_DMA(&hadc1, (uint32_t *)adc_dma_buffer, TOTAL_BUF_LEN);
  HAL_TIM_Base_Start(&htim3);

  ili_fill(0x0000);
  draw_startup_splash();
  delay(3000);
  ili_fill(0x0000);
  if (new_display_mode)
  {
    draw_new_layout(simple_scale_mode);
  }
  else
  {
    draw_legacy_layout();
  }
}

static inline void update_vu_average(uint32_t target_q8, uint32_t &average_q8)
{
  if (target_q8 > average_q8)
  {
    average_q8 += ((target_q8 - average_q8) * VU_RECTIFIED_ALPHA_Q16 + 32768) >> 16;
  }
  else
  {
    average_q8 -= ((average_q8 - target_q8) * VU_RECTIFIED_ALPHA_Q16 + 32768) >> 16;
  }
}

uint32_t integer_sqrt(uint64_t n);
int16_t value_to_db(uint32_t val);

static const uint16_t DB_THRESHOLD_SAMPLES[] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 12,                                     // -40..-31
    13, 15, 16, 18, 21, 23, 26, 29, 33, 37, 41, 46, 52, 58, 65, 73,
    82, 92, 104, 116, 130, 146, 164, 184, 207, 232, 260, 292, 327,
    367, 412, 462, 519, 582, 653, 733, 822, 922, 1035, 1161, 1303,
    1462, 1640, 1841, 2065};

static inline uint16_t peak_attack_threshold(int16_t peak_db)
{
  int index = peak_db - VU_DB_FLOOR;
  if (index < 0)
    index = 0;
  const int last_index =
      sizeof(DB_THRESHOLD_SAMPLES) / sizeof(DB_THRESHOLD_SAMPLES[0]) - 1;
  if (index > last_index)
    index = last_index;
  return DB_THRESHOLD_SAMPLES[index];
}

static inline int32_t rounded_half(int32_t value)
{
  return value >= 0 ? (value + 1) / 2 : (value - 1) / 2;
}

static inline int32_t rounded_divide(int32_t numerator, int32_t denominator)
{
  return numerator >= 0
      ? (numerator + denominator / 2) / denominator
      : (numerator - denominator / 2) / denominator;
}

static void update_peak_envelope(uint32_t block_peak,
                                 volatile int16_t &peak_db,
                                 volatile uint32_t &hold_blocks,
                                 volatile int32_t &decay_accum,
                                 bool clamp_peak)
{
  if (clamp_peak)
  {
    peak_db = VU_DB_SILENCE;
    hold_blocks = 0;
    decay_accum = 0;
    return;
  }

  const int16_t current_peak_db = peak_db;
  if (block_peak <= 3)
  {
    if (VU_DB_SILENCE >= current_peak_db)
    {
      peak_db = VU_DB_SILENCE;
      hold_blocks = CONFIG_PK_HOLD_BLOCKS;
      decay_accum = 0;
      return;
    }
  }
  else if (block_peak >= peak_attack_threshold(current_peak_db))
  {
    const int16_t instant_peak_db = value_to_db(block_peak);
    if (instant_peak_db >= current_peak_db)
    {
      peak_db = instant_peak_db;
      hold_blocks = CONFIG_PK_HOLD_BLOCKS;
      decay_accum = 0;
      return;
    }
  }

  if (hold_blocks > 0)
  {
    hold_blocks--;
    return;
  }
  if (current_peak_db <= VU_DB_SILENCE)
    return;

  decay_accum += CONFIG_PK_DECAY_STEP_FRAC;
  const int32_t whole_step = decay_accum >> PK_DECAY_FRAC_BITS;
  if (whole_step > 0)
  {
    decay_accum -= whole_step << PK_DECAY_FRAC_BITS;
    peak_db -= whole_step;
    if (peak_db < VU_DB_SILENCE)
    {
      peak_db = VU_DB_SILENCE;
      decay_accum = 0;
    }
  }
}

static inline uint16_t rising_crossing_fraction_q16(int32_t previous,
                                                    int32_t current,
                                                    int32_t crossing_level)
{
  const uint32_t distance = static_cast<uint32_t>(current - previous);
  const uint32_t offset =
      static_cast<uint32_t>(crossing_level - previous) << 16;
  return static_cast<uint16_t>((offset + distance / 2) / distance);
}

static inline int32_t unpack_signed_sample(uint32_t packed_sample)
{
  const uint32_t sample = packed_sample & 0xFFFF;
  return sample & 0x8000
      ? static_cast<int32_t>(sample) - 0x10000
      : static_cast<int32_t>(sample);
}

static inline void record_rising_crossing(DmaFrequencyMetrics &metrics,
                                          uint32_t sample_index,
                                          int32_t previous,
                                          int32_t current)
{
  const uint32_t sample_pair =
      (static_cast<uint32_t>(static_cast<uint16_t>(previous)) << 16) |
      static_cast<uint16_t>(current);
  if (metrics.crossing_count == 0)
  {
    metrics.first_sample_index = sample_index;
    metrics.first_sample_pair = sample_pair;
  }
  metrics.last_sample_index = sample_index;
  metrics.last_sample_pair = sample_pair;
  metrics.crossing_count++;
}

static void copy_frequency_metrics(FrequencyFrameMetrics &destination,
                                   const volatile DmaFrequencyMetrics &source)
{
  destination.crossing_count = source.crossing_count;
  if (source.crossing_count == 0)
    return;

  destination.first_sample_index = source.first_sample_index;
  destination.last_sample_index = source.last_sample_index;
  destination.first_sample_fraction_q16 = rising_crossing_fraction_q16(
      unpack_signed_sample(source.first_sample_pair >> 16),
      unpack_signed_sample(source.first_sample_pair),
      FREQUENCY_CROSSING_HYSTERESIS);
  destination.last_sample_fraction_q16 = rising_crossing_fraction_q16(
      unpack_signed_sample(source.last_sample_pair >> 16),
      unpack_signed_sample(source.last_sample_pair),
      FREQUENCY_CROSSING_HYSTERESIS);
}

static void process_dma_block(uint32_t source_offset)
{
  FrameMetrics &metrics = const_cast<FrameMetrics &>(metric_buffers[active_metrics_index]);

  uint32_t tracked_dc_ch0 = (dc_accum_ch0 + 32) >> 6;
  uint32_t tracked_dc_ch1 = (dc_accum_ch1 + 32) >> 6;

  uint32_t block_sum_ch0 = 0;
  uint32_t block_sum_ch1 = 0;
  uint32_t sum_abs_ch0 = 0, sum_abs_ch1 = 0, sum_abs_sum = 0, sum_abs_diff = 0;
  uint32_t sum_sq_ch0 = 0, sum_sq_ch1 = 0;
  uint32_t block_peak_ch0 = 0;
  uint32_t block_peak_ch1 = 0;
  uint32_t block_peak_sum = 0;
  uint32_t block_peak_diff = 0;

  for (uint32_t index = 0; index < SAMPLES_PER_BLOCK; index++)
  {
    uint32_t packed_value = adc_dma_buffer[source_offset + index];
    uint32_t raw_ch0 = packed_value & 0xFFFF;
    uint32_t raw_ch1 = packed_value >> 16;
    block_sum_ch0 += raw_ch0;
    block_sum_ch1 += raw_ch1;

    int32_t ac_ch0 = (int32_t)raw_ch0 - (int32_t)tracked_dc_ch0;
    int32_t ac_ch1 = (int32_t)raw_ch1 - (int32_t)tracked_dc_ch1;
    int32_t ac_sum = rounded_half(ac_ch0 + ac_ch1);
    int32_t ac_diff = rounded_half(ac_ch0 - ac_ch1);

    if (debug_info_mode)
    {
      const uint32_t current_sample_index = audio_sample_index++;
      if (ac_ch0 <= -FREQUENCY_CROSSING_HYSTERESIS)
        frequency_crossing_armed_ch0 = true;
      if (frequency_crossing_armed_ch0 &&
          previous_ac_ch0 <= FREQUENCY_CROSSING_HYSTERESIS &&
          ac_ch0 > FREQUENCY_CROSSING_HYSTERESIS)
      {
        record_rising_crossing(metrics.frequency_ch0, current_sample_index - 1,
                               previous_ac_ch0, ac_ch0);
        frequency_crossing_armed_ch0 = false;
      }
      previous_ac_ch0 = ac_ch0;

      if (ac_ch1 <= -FREQUENCY_CROSSING_HYSTERESIS)
        frequency_crossing_armed_ch1 = true;
      if (frequency_crossing_armed_ch1 &&
          previous_ac_ch1 <= FREQUENCY_CROSSING_HYSTERESIS &&
          ac_ch1 > FREQUENCY_CROSSING_HYSTERESIS)
      {
        record_rising_crossing(metrics.frequency_ch1, current_sample_index - 1,
                               previous_ac_ch1, ac_ch1);
        frequency_crossing_armed_ch1 = false;
      }
      previous_ac_ch1 = ac_ch1;
    }

    uint32_t abs_ch0 = ac_ch0 < 0 ? -ac_ch0 : ac_ch0;
    uint32_t abs_ch1 = ac_ch1 < 0 ? -ac_ch1 : ac_ch1;
    uint32_t abs_sum = ac_sum < 0 ? -ac_sum : ac_sum;
    uint32_t abs_diff = ac_diff < 0 ? -ac_diff : ac_diff;

    sum_sq_ch0 += static_cast<uint32_t>(ac_ch0 * ac_ch0);
    sum_sq_ch1 += static_cast<uint32_t>(ac_ch1 * ac_ch1);
    sum_abs_ch0 += abs_ch0;
    sum_abs_ch1 += abs_ch1;
    sum_abs_sum += abs_sum;
    sum_abs_diff += abs_diff;

    if (abs_ch0 > block_peak_ch0)
      block_peak_ch0 = abs_ch0;
    if (abs_ch1 > block_peak_ch1)
      block_peak_ch1 = abs_ch1;
    if (abs_sum > block_peak_sum)
      block_peak_sum = abs_sum;
    if (abs_diff > block_peak_diff)
      block_peak_diff = abs_diff;
  }

  update_peak_envelope(block_peak_ch0, pk_db_ch0, pk_hold_blocks_ch0,
                       pk_decay_accum_ch0, pk_mask_ch0);
  update_peak_envelope(block_peak_ch1, pk_db_ch1, pk_hold_blocks_ch1,
                       pk_decay_accum_ch1, pk_mask_ch1);
  update_peak_envelope(block_peak_sum, pk_db_sum, pk_hold_blocks_sum,
                       pk_decay_accum_sum, pk_mask_sum);
  update_peak_envelope(block_peak_diff, pk_db_diff, pk_hold_blocks_diff,
                       pk_decay_accum_diff, pk_mask_diff);

  const int32_t dc_delta_ch0 = rounded_divide(
      static_cast<int32_t>(block_sum_ch0 * 64) -
          static_cast<int32_t>(dc_accum_ch0 * SAMPLES_PER_BLOCK),
      SAMPLES_PER_BLOCK * 64);
  const int32_t dc_delta_ch1 = rounded_divide(
      static_cast<int32_t>(block_sum_ch1 * 64) -
          static_cast<int32_t>(dc_accum_ch1 * SAMPLES_PER_BLOCK),
      SAMPLES_PER_BLOCK * 64);
  dc_accum_ch0 += dc_delta_ch0;
  dc_accum_ch1 += dc_delta_ch1;

  metrics.sum_squares_ch0 += sum_sq_ch0;
  metrics.sum_squares_ch1 += sum_sq_ch1;
  if (block_peak_ch0 > metrics.max_peak_ch0)
    metrics.max_peak_ch0 = block_peak_ch0;
  if (block_peak_ch1 > metrics.max_peak_ch1)
    metrics.max_peak_ch1 = block_peak_ch1;

  uint32_t block_rectified_ch0_q8 =
      ((sum_abs_ch0 << VU_RECTIFIED_FRAC_BITS) + SAMPLES_PER_BLOCK / 2) / SAMPLES_PER_BLOCK;
  uint32_t block_rectified_ch1_q8 =
      ((sum_abs_ch1 << VU_RECTIFIED_FRAC_BITS) + SAMPLES_PER_BLOCK / 2) / SAMPLES_PER_BLOCK;
  uint32_t block_rectified_sum_q8 =
      ((sum_abs_sum << VU_RECTIFIED_FRAC_BITS) + SAMPLES_PER_BLOCK / 2) / SAMPLES_PER_BLOCK;
  uint32_t block_rectified_diff_q8 =
      ((sum_abs_diff << VU_RECTIFIED_FRAC_BITS) + SAMPLES_PER_BLOCK / 2) / SAMPLES_PER_BLOCK;
  update_vu_average(block_rectified_ch0_q8, vu_rectified_stage1_ch0_q8);
  update_vu_average(block_rectified_ch1_q8, vu_rectified_stage1_ch1_q8);
  update_vu_average(block_rectified_sum_q8, vu_rectified_stage1_sum_q8);
  update_vu_average(block_rectified_diff_q8, vu_rectified_stage1_diff_q8);
  update_vu_average(vu_rectified_stage1_ch0_q8, vu_rectified_stage2_ch0_q8);
  update_vu_average(vu_rectified_stage1_ch1_q8, vu_rectified_stage2_ch1_q8);
  update_vu_average(vu_rectified_stage1_sum_q8, vu_rectified_stage2_sum_q8);
  update_vu_average(vu_rectified_stage1_diff_q8, vu_rectified_stage2_diff_q8);

  frame_block_counter++;
  if (frame_block_counter >= BLOCKS_PER_DISPLAY)
  {
    uint8_t completed_index = active_metrics_index;
    metric_buffers[completed_index].sequence = ++completed_frame_sequence;
    active_metrics_index ^= 1;
    metric_buffers[active_metrics_index].sum_squares_ch0 = 0;
    metric_buffers[active_metrics_index].sum_squares_ch1 = 0;
    metric_buffers[active_metrics_index].max_peak_ch0 = 0;
    metric_buffers[active_metrics_index].max_peak_ch1 = 0;
    metric_buffers[active_metrics_index].frequency_ch0.crossing_count = 0;
    metric_buffers[active_metrics_index].frequency_ch1.crossing_count = 0;
    ready_metrics_index = completed_index;
    frame_metrics_ready = true;
    frame_block_counter = 0;
  }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  process_dma_block(0);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  process_dma_block(SAMPLES_PER_BLOCK);
}

uint32_t integer_sqrt(uint64_t n)
{
  if (n == 0)
    return 0;
  uint64_t x = n;
  uint64_t y = (x + 1) >> 1;
  while (y < x)
  {
    x = y;
    y = (x + n / x) >> 1;
  }
  return (uint32_t)x;
}

static uint32_t rounded_rms(uint64_t sum_squares, uint32_t sample_count)
{
  const uint32_t floor_rms = integer_sqrt(sum_squares / sample_count);
  const uint64_t midpoint_squared =
      4ULL * floor_rms * floor_rms + 4ULL * floor_rms + 1;
  if (4ULL * sum_squares >= static_cast<uint64_t>(sample_count) * midpoint_squared &&
      floor_rms < UINT32_MAX)
    return floor_rms + 1;
  return floor_rms;
}

static int32_t rounded_hundredths(double value)
{
  const double scaled = value * 100.0;
  return static_cast<int32_t>(scaled >= 0.0 ? scaled + 0.5 : scaled - 0.5);
}

static void accumulate_frequency_metrics(FrequencyFrameMetrics &accumulated,
                                         const FrequencyFrameMetrics &frame)
{
  if (frame.crossing_count == 0)
    return;

  if (accumulated.crossing_count == 0)
  {
    accumulated.first_sample_index = frame.first_sample_index;
    accumulated.first_sample_fraction_q16 =
        frame.first_sample_fraction_q16;
  }
  accumulated.crossing_count += frame.crossing_count;
  accumulated.last_sample_index = frame.last_sample_index;
  accumulated.last_sample_fraction_q16 = frame.last_sample_fraction_q16;
}

static bool calculate_frequency_hundredths(
    const FrequencyFrameMetrics &crossings, int32_t &frequency_hundredths)
{
  if (crossings.crossing_count < 3)
    return false;

  const uint32_t sample_delta =
      crossings.last_sample_index - crossings.first_sample_index;
  const int32_t fraction_delta =
      static_cast<int32_t>(crossings.last_sample_fraction_q16) -
      crossings.first_sample_fraction_q16;
  const int64_t elapsed_q16 =
      (static_cast<int64_t>(sample_delta) << 16) + fraction_delta;
  if (elapsed_q16 <= 0)
    return false;

  const uint64_t cycle_count = crossings.crossing_count - 1;
  const uint64_t numerator =
      cycle_count * AUDIO_SAMPLE_RATE_HZ * 100ULL * 65536ULL;
  const uint64_t measured_frequency_hundredths =
      (numerator + static_cast<uint64_t>(elapsed_q16) / 2) /
      static_cast<uint64_t>(elapsed_q16);
  if (measured_frequency_hundredths == 0 ||
      measured_frequency_hundredths >=
          (AUDIO_SAMPLE_RATE_HZ / 2) * 100ULL)
    return false;

  frequency_hundredths =
      static_cast<int32_t>(measured_frequency_hundredths);
  return true;
}

static DebugAudioChannelStats calculate_channel_debug_stats(
    uint64_t sum_squares, uint32_t peak)
{
  const uint32_t sample_count = TOTAL_SAMPLES * DEBUG_STATS_FRAMES;
  const double rms_mv = sqrt(static_cast<double>(sum_squares) / sample_count) *
                        RMS_MILLIVOLTS_PER_ADC_COUNT;
  const double peak_mv = peak * RMS_MILLIVOLTS_PER_ADC_COUNT;

  DebugAudioChannelStats stats = {};
  stats.rms_millivolts_hundredths = rounded_hundredths(rms_mv);
  stats.peak_millivolts = static_cast<int32_t>(peak_mv + 0.5);
  stats.peak_to_peak_millivolts = stats.peak_millivolts * 2;
  stats.signal_valid = rms_mv > 0.0;
  if (stats.signal_valid)
  {
    stats.db_hundredths =
        rounded_hundredths(20.0 * log10(rms_mv / RMS_REFERENCE_MILLIVOLTS));
    if (peak_mv > 0.0)
      stats.crest_factor_hundredths =
          rounded_hundredths(peak_mv / rms_mv);
  }
  return stats;
}

static DebugAudioStats calculate_debug_stats(uint64_t sum_squares_ch0,
                                             uint64_t sum_squares_ch1,
                                             uint32_t peak_ch0,
                                             uint32_t peak_ch1)
{
  DebugAudioStats stats = {};
  stats.left = calculate_channel_debug_stats(sum_squares_ch0, peak_ch0);
  stats.right = calculate_channel_debug_stats(sum_squares_ch1, peak_ch1);
  return stats;
}

static bool debug_stats_exceed_max_13_db(const DebugAudioStats &stats)
{
  return latest_debug_stats_valid &&
         ((stats.left.signal_valid && stats.left.db_hundredths > 1300) ||
          (stats.right.signal_valid && stats.right.db_hundredths > 1300));
}

static bool debug_stats_below_min_35_db(const DebugAudioStats &stats)
{
  return latest_debug_stats_valid &&
         ((!stats.left.signal_valid || stats.left.db_hundredths < -3500) ||
          (!stats.right.signal_valid || stats.right.db_hundredths < -3500));
}

static void append_literal(char *line, size_t &position, const char *text)
{
  while (*text)
    line[position++] = *text++;
}

static void append_padded_field(char *line, size_t &position,
                                uint8_t width, const char *text)
{
  const size_t length = strlen(text);
  if (length > width)
  {
    memset(line + position, '#', width);
    position += width;
    return;
  }

  const size_t padding = width - length;
  memset(line + position, ' ', padding);
  position += padding;
  memcpy(line + position, text, length);
  position += length;
}

static void append_hundredths_field(char *line, size_t &position,
                                    uint8_t width, int32_t value,
                                    bool force_sign)
{
  const bool negative = value < 0;
  const int64_t magnitude = negative ? -static_cast<int64_t>(value) : value;
  char formatted[16] = {};
  const char *sign = negative ? "-" : (force_sign ? "+" : "");

  for (int precision = 2; precision >= 0; precision--)
  {
    uint64_t whole = 0;
    uint32_t fraction = 0;
    if (precision == 2)
    {
      whole = static_cast<uint64_t>(magnitude) / 100;
      fraction = static_cast<uint32_t>(magnitude) % 100;
      snprintf(formatted, sizeof(formatted), "%s%lu.%02lu", sign,
               static_cast<unsigned long>(whole),
               static_cast<unsigned long>(fraction));
    }
    else if (precision == 1)
    {
      const uint64_t tenths = (static_cast<uint64_t>(magnitude) + 5) / 10;
      whole = tenths / 10;
      fraction = static_cast<uint32_t>(tenths % 10);
      snprintf(formatted, sizeof(formatted), "%s%lu.%lu", sign,
               static_cast<unsigned long>(whole),
               static_cast<unsigned long>(fraction));
    }
    else
    {
      whole = (static_cast<uint64_t>(magnitude) + 50) / 100;
      snprintf(formatted, sizeof(formatted), "%s%lu", sign,
               static_cast<unsigned long>(whole));
    }

    if (strlen(formatted) <= width)
      break;
  }

  append_padded_field(line, position, width, formatted);
}

static void append_integer_field(char *line, size_t &position,
                                 uint8_t width, int32_t value,
                                 bool force_sign)
{
  const bool negative = value < 0;
  const uint64_t magnitude = negative
      ? -static_cast<int64_t>(value)
      : static_cast<uint64_t>(value);
  const char *sign = negative ? "-" : (force_sign ? "+" : "");
  char formatted[16];
  snprintf(formatted, sizeof(formatted), "%s%lu", sign,
           static_cast<unsigned long>(magnitude));
  append_padded_field(line, position, width, formatted);
}

static void append_debug_stats_header_channel(char *line, size_t &position)
{
  append_padded_field(line, position, 6, "RMSmV");
  append_literal(line, position, " ");
  append_padded_field(line, position, 5, "dB");
  append_literal(line, position, " ");
  append_padded_field(line, position, 6, "Vp");
  append_literal(line, position, " ");
  append_padded_field(line, position, 6, "Vpp");
  append_literal(line, position, " ");
  append_padded_field(line, position, 5, "Crest");
  append_literal(line, position, " ");
  append_padded_field(line, position, 8, "Hz");
}

static void append_debug_stats_channel(char *line, size_t &position,
                                       const DebugAudioChannelStats &stats)
{
  append_hundredths_field(line, position, 6,
                          stats.rms_millivolts_hundredths, false);
  append_literal(line, position, " ");
  if (stats.signal_valid)
    append_hundredths_field(line, position, 5, stats.db_hundredths, false);
  else
    append_padded_field(line, position, 5, "---");
  append_literal(line, position, " ");
  append_integer_field(line, position, 6, stats.peak_millivolts, false);
  append_literal(line, position, " ");
  append_integer_field(line, position, 6, stats.peak_to_peak_millivolts, false);
  append_literal(line, position, " ");
  if (stats.signal_valid)
    append_hundredths_field(line, position, 5, stats.crest_factor_hundredths, false);
  else
    append_padded_field(line, position, 5, "---");
  append_literal(line, position, " ");
  if (stats.frequency_valid)
    append_hundredths_field(line, position, 8,
                            stats.frequency_hundredths, false);
  else
    append_padded_field(line, position, 8, "---");
}

static void append_relative_stats_channel(char *line, size_t &position,
                                          const DebugAudioChannelStats &current,
                                          const DebugAudioChannelStats &reference)
{
  append_hundredths_field(
      line, position, 6,
      current.rms_millivolts_hundredths - reference.rms_millivolts_hundredths,
      true);
  append_literal(line, position, " ");
  if (current.signal_valid && reference.signal_valid)
    append_hundredths_field(line, position, 5,
                            current.db_hundredths - reference.db_hundredths,
                            true);
  else
    append_padded_field(line, position, 5, "---");
  append_literal(line, position, " ");
  append_integer_field(line, position, 6,
                       current.peak_millivolts - reference.peak_millivolts,
                       true);
  append_literal(line, position, " ");
  append_integer_field(line, position, 6,
                       current.peak_to_peak_millivolts -
                           reference.peak_to_peak_millivolts,
                       true);
}

static void build_debug_stats_lines(char *header, char *left, char *right,
                                    char *relative_left, char *relative_right)
{
  size_t position = 0;
  append_literal(header, position, "  ");
  append_debug_stats_header_channel(header, position);
  header[position] = '\0';

  position = 0;
  append_literal(left, position, "L ");
  append_debug_stats_channel(left, position, latest_debug_stats.left);
  left[position] = '\0';

  position = 0;
  append_literal(right, position, "R ");
  append_debug_stats_channel(right, position, latest_debug_stats.right);
  right[position] = '\0';

  if (!rel_mode_enabled)
  {
    relative_left[0] = '\0';
    relative_right[0] = '\0';
    return;
  }

  position = 0;
  append_literal(relative_left, position, "REL L");
  append_relative_stats_channel(relative_left, position, latest_debug_stats.left,
                                rel_reference_stats.left);
  relative_left[position] = '\0';

  position = 0;
  append_literal(relative_right, position, "REL R");
  append_relative_stats_channel(relative_right, position, latest_debug_stats.right,
                                rel_reference_stats.right);
  relative_right[position] = '\0';
}

static bool update_rel_button(uint32_t now_ms)
{
  const bool reading_high = digitalRead(REL_BUTTON_PIN) == HIGH;
  if (reading_high != rel_button_last_high)
  {
    rel_button_last_high = reading_high;
    rel_button_changed_at_ms = now_ms;
  }

  if (reading_high == rel_button_stable_high ||
      now_ms - rel_button_changed_at_ms < 25)
    return false;

  rel_button_stable_high = reading_high;
  if (rel_button_stable_high)
    return false;

  if (rel_mode_enabled)
    rel_mode_enabled = false;
  else if (latest_debug_stats_valid)
  {
    rel_reference_stats = latest_debug_stats;
    rel_mode_enabled = true;
  }
  else
    return false;

  return true;
}

static void format_debug_db(char *text, size_t text_size, int16_t value)
{
  if (value == VU_DB_SILENCE)
    snprintf(text, text_size, "---");
  else
    snprintf(text, text_size, "%+d", value);
}

// Binary search table lookup for -40 through +13 dB, with +14 as the ceiling.
int16_t value_to_db(uint32_t val) {
    const int N =
        sizeof(DB_THRESHOLD_SAMPLES) / sizeof(DB_THRESHOLD_SAMPLES[0]);

    if (val < DB_THRESHOLD_SAMPLES[0]) return VU_DB_SILENCE;
    if (val >= DB_THRESHOLD_SAMPLES[N - 1]) return VU_DB_CEILING;

    int lo = 1, hi = N - 1;
    while (lo < hi) {
        int mid = (lo + hi) >> 1;
        if (val < DB_THRESHOLD_SAMPLES[mid]) hi = mid;
        else lo = mid + 1;
    }

    return VU_DB_FLOOR + (lo - 1);
}


void loop()
{

  static uint32_t frame_work_total_us = 0;
  static uint32_t frame_work_percent = 0;
  static uint8_t silent_frames_in_window = 0;
  static uint8_t active_frames_in_window = 0;
  static uint16_t consecutive_silent_seconds = 0;
  static bool display_is_on = true;
  static uint32_t audio_window_start_ms = millis();
  static uint64_t debug_sum_squares_ch0 = 0;
  static uint64_t debug_sum_squares_ch1 = 0;
  static uint32_t debug_peak_ch0 = 0;
  static uint32_t debug_peak_ch1 = 0;
  static FrequencyFrameMetrics debug_frequency_ch0 = {};
  static FrequencyFrameMetrics debug_frequency_ch1 = {};
  static uint8_t frequency_empty_windows_ch0 = 0;
  static uint8_t frequency_empty_windows_ch1 = 0;
  static uint8_t frequency_frames_accumulated = 0;
  static bool frequency_crossing_seen_window_ch0 = false;
  static bool frequency_crossing_seen_window_ch1 = false;
  static uint8_t debug_frames_accumulated = 0;
  static uint32_t last_debug_frame_sequence = 0;

  FrameMetrics frame = {};
  FrequencyFrameMetrics frame_frequency_ch0 = {};
  FrequencyFrameMetrics frame_frequency_ch1 = {};
  uint32_t vu_rectified_ch0_q8 = 0;
  uint32_t vu_rectified_ch1_q8 = 0;
  uint32_t vu_rectified_sum_q8 = 0;
  uint32_t vu_rectified_diff_q8 = 0;
  bool display_frame_triggered = false;

  noInterrupts();
  uint32_t reading0 = micros();

  if (frame_metrics_ready)
  {
    uint8_t ready_index = ready_metrics_index;
    frame.sum_squares_ch0 = metric_buffers[ready_index].sum_squares_ch0;
    frame.sum_squares_ch1 = metric_buffers[ready_index].sum_squares_ch1;
    frame.max_peak_ch0 = metric_buffers[ready_index].max_peak_ch0;
    frame.max_peak_ch1 = metric_buffers[ready_index].max_peak_ch1;
    copy_frequency_metrics(frame_frequency_ch0,
                           metric_buffers[ready_index].frequency_ch0);
    copy_frequency_metrics(frame_frequency_ch1,
                           metric_buffers[ready_index].frequency_ch1);
    frame.sequence = metric_buffers[ready_index].sequence;
    vu_rectified_ch0_q8 = vu_rectified_stage2_ch0_q8;
    vu_rectified_ch1_q8 = vu_rectified_stage2_ch1_q8;
    vu_rectified_sum_q8 = vu_rectified_stage2_sum_q8;
    vu_rectified_diff_q8 = vu_rectified_stage2_diff_q8;
    frame_metrics_ready = false;
    display_frame_triggered = true;
  }
  interrupts();

  if (debug_info_mode && display_frame_triggered)
  {
    if (last_debug_frame_sequence != 0 &&
        frame.sequence != last_debug_frame_sequence + 1)
    {
      debug_sum_squares_ch0 = 0;
      debug_sum_squares_ch1 = 0;
      debug_peak_ch0 = 0;
      debug_peak_ch1 = 0;
      debug_frequency_ch0 = {};
      debug_frequency_ch1 = {};
      frequency_empty_windows_ch0 = 0;
      frequency_empty_windows_ch1 = 0;
      frequency_frames_accumulated = 0;
      frequency_crossing_seen_window_ch0 = false;
      frequency_crossing_seen_window_ch1 = false;
      latest_debug_stats.left.frequency_valid = false;
      latest_debug_stats.right.frequency_valid = false;
      debug_frames_accumulated = 0;
    }
    last_debug_frame_sequence = frame.sequence;

    debug_sum_squares_ch0 += frame.sum_squares_ch0;
    debug_sum_squares_ch1 += frame.sum_squares_ch1;
    if (frame.max_peak_ch0 > debug_peak_ch0)
      debug_peak_ch0 = frame.max_peak_ch0;
    if (frame.max_peak_ch1 > debug_peak_ch1)
      debug_peak_ch1 = frame.max_peak_ch1;
    accumulate_frequency_metrics(debug_frequency_ch0, frame_frequency_ch0);
    accumulate_frequency_metrics(debug_frequency_ch1, frame_frequency_ch1);
    frequency_crossing_seen_window_ch0 |=
        frame_frequency_ch0.crossing_count > 0;
    frequency_crossing_seen_window_ch1 |=
        frame_frequency_ch1.crossing_count > 0;
    debug_frames_accumulated++;

    if (debug_frames_accumulated >= DEBUG_STATS_FRAMES)
    {
      DebugAudioStats updated_debug_stats = calculate_debug_stats(
          debug_sum_squares_ch0, debug_sum_squares_ch1,
          debug_peak_ch0, debug_peak_ch1);
      if (latest_debug_stats_valid)
      {
        updated_debug_stats.left.frequency_hundredths =
            latest_debug_stats.left.frequency_hundredths;
        updated_debug_stats.left.frequency_valid =
            latest_debug_stats.left.frequency_valid;
        updated_debug_stats.right.frequency_hundredths =
            latest_debug_stats.right.frequency_hundredths;
        updated_debug_stats.right.frequency_valid =
            latest_debug_stats.right.frequency_valid;
      }
      latest_debug_stats = updated_debug_stats;
      latest_debug_stats_valid = true;
      if (debug_stats_exceed_max_13_db(latest_debug_stats))
        over_range_warning_visible = !over_range_warning_visible;
      else
        over_range_warning_visible = false;

      char header[64];
      char left[64];
      char right[64];
      char relative_left[64];
      char relative_right[64];
      build_debug_stats_lines(header, left, right, relative_left,
                              relative_right);
      Serial.println(left);
      Serial.println(right);

      debug_stats_dirty = true;
      debug_sum_squares_ch0 = 0;
      debug_sum_squares_ch1 = 0;
      debug_peak_ch0 = 0;
      debug_peak_ch1 = 0;
      debug_frames_accumulated = 0;
    }

    frequency_frames_accumulated++;
    if (frequency_frames_accumulated >= FREQUENCY_WINDOW_FRAMES)
    {
      frequency_empty_windows_ch0 = frequency_crossing_seen_window_ch0
          ? 0
          : (frequency_empty_windows_ch0 < FREQUENCY_STALE_WINDOWS
                 ? frequency_empty_windows_ch0 + 1
                 : FREQUENCY_STALE_WINDOWS);
      frequency_empty_windows_ch1 = frequency_crossing_seen_window_ch1
          ? 0
          : (frequency_empty_windows_ch1 < FREQUENCY_STALE_WINDOWS
                 ? frequency_empty_windows_ch1 + 1
                 : FREQUENCY_STALE_WINDOWS);
      frequency_crossing_seen_window_ch0 = false;
      frequency_crossing_seen_window_ch1 = false;

      int32_t frequency_hundredths = 0;
      const bool frequency_valid_ch0 = calculate_frequency_hundredths(
          debug_frequency_ch0, frequency_hundredths);
      if (frequency_valid_ch0)
      {
        latest_debug_stats.left.frequency_hundredths = frequency_hundredths;
        latest_debug_stats.left.frequency_valid = true;
      }
      else if (frequency_empty_windows_ch0 >= FREQUENCY_STALE_WINDOWS)
      {
        latest_debug_stats.left.frequency_valid = false;
      }

      frequency_hundredths = 0;
      const bool frequency_valid_ch1 = calculate_frequency_hundredths(
          debug_frequency_ch1, frequency_hundredths);
      if (frequency_valid_ch1)
      {
        latest_debug_stats.right.frequency_hundredths = frequency_hundredths;
        latest_debug_stats.right.frequency_valid = true;
      }
      else if (frequency_empty_windows_ch1 >= FREQUENCY_STALE_WINDOWS)
      {
        latest_debug_stats.right.frequency_valid = false;
      }

      if (debug_frequency_ch0.crossing_count >= 3 ||
          frequency_empty_windows_ch0 >= FREQUENCY_STALE_WINDOWS)
        debug_frequency_ch0 = {};
      if (debug_frequency_ch1.crossing_count >= 3 ||
          frequency_empty_windows_ch1 >= FREQUENCY_STALE_WINDOWS)
        debug_frequency_ch1 = {};
      frequency_frames_accumulated = 0;
      debug_stats_dirty = true;
    }
  }

  if (debug_info_mode && update_rel_button(millis()))
    debug_stats_dirty = true;

  if (display_frame_triggered)
  {
    uint32_t raw_rms_ch0 = rounded_rms(frame.sum_squares_ch0, TOTAL_SAMPLES);
    uint32_t raw_rms_ch1 = rounded_rms(frame.sum_squares_ch1, TOTAL_SAMPLES);

    if (raw_rms_ch0 <= 2)
      raw_rms_ch0 = 0;
    if (raw_rms_ch1 <= 2)
      raw_rms_ch1 = 0;

    uint32_t calibrated_vu_ch0 = (uint32_t)(((uint64_t)vu_rectified_ch0_q8 * VU_RECTIFIED_TO_PEAK_Q12 + (1ULL << 19)) >> 20);
    uint32_t calibrated_vu_ch1 = (uint32_t)(((uint64_t)vu_rectified_ch1_q8 * VU_RECTIFIED_TO_PEAK_Q12 + (1ULL << 19)) >> 20);
    uint32_t calibrated_vu_sum = (uint32_t)(((uint64_t)vu_rectified_sum_q8 * VU_RECTIFIED_TO_PEAK_Q12 + (1ULL << 19)) >> 20);
    uint32_t calibrated_vu_diff = (uint32_t)(((uint64_t)vu_rectified_diff_q8 * VU_RECTIFIED_TO_PEAK_Q12 + (1ULL << 19)) >> 20);

    int16_t final_vu_db_ch0 = value_to_db(calibrated_vu_ch0);
    int16_t final_vu_db_ch1 = value_to_db(calibrated_vu_ch1);
    int16_t final_vu_db_sum = value_to_db(calibrated_vu_sum);
    int16_t final_vu_db_diff = value_to_db(calibrated_vu_diff);
    latest_sum_db = final_vu_db_sum;
    latest_difference_db = final_vu_db_diff;

    noInterrupts();
    pk_mask_ch0 = final_vu_db_ch0 == VU_DB_SILENCE;
    pk_mask_ch1 = final_vu_db_ch1 == VU_DB_SILENCE;
    pk_mask_sum = final_vu_db_sum == VU_DB_SILENCE;
    pk_mask_diff = final_vu_db_diff == VU_DB_SILENCE;
    const int16_t display_peak_ch0 = pk_db_ch0;
    const int16_t display_peak_ch1 = pk_db_ch1;
    const int16_t display_peak_sum = pk_db_sum;
    const int16_t display_peak_diff = pk_db_diff;
    interrupts();

    bool is_silent_now =
        (final_vu_db_ch0 == VU_DB_SILENCE && display_peak_ch0 == VU_DB_SILENCE) &&
        (final_vu_db_ch1 == VU_DB_SILENCE && display_peak_ch1 == VU_DB_SILENCE) &&
        (final_vu_db_sum == VU_DB_SILENCE && display_peak_sum == VU_DB_SILENCE) &&
        (final_vu_db_diff == VU_DB_SILENCE && display_peak_diff == VU_DB_SILENCE);

    // Count one-second windows of audio frames. A window is considered
    // silent or active only when at least 20 of its nominal 25 frames agree.
    if (is_silent_now)
    {
      silent_frames_in_window++;
    }
    else
    {
      active_frames_in_window++;
    }

    uint32_t now_ms = millis();
    if (now_ms - audio_window_start_ms >= 1000)
    {
      if (display_is_on)
      {
        if (silent_frames_in_window >= AUDIO_FRAMES_REQUIRED)
        {
          consecutive_silent_seconds++;
        }
        else
        {
          consecutive_silent_seconds = 0;
        }

        if (consecutive_silent_seconds >= DISPLAY_OFF_SILENCE_SECONDS)
        {
          // LCD Backlight off, Clear the LCD
          Serial.println("Display off");
          digitalWrite(LCD_BACKLIGHT_PIN, LOW);
          ili_fill(0x0000);
          display_is_on = false;
        }
      }
      else if (active_frames_in_window >= AUDIO_FRAMES_REQUIRED)
      {
        // This is the first serial message after an off period.
        Serial.println("Display on");
        if (new_display_mode)
        {
          draw_new_layout(simple_scale_mode);
        }
        else
        {
          draw_legacy_layout();
        }
        digitalWrite(LCD_BACKLIGHT_PIN, HIGH);
        display_is_on = true;
        consecutive_silent_seconds = 0;
        if (debug_info_mode)
          debug_stats_dirty = true;
      }

      audio_window_start_ms = now_ms;
      silent_frames_in_window = 0;
      active_frames_in_window = 0;
    }

    bool should_update_display = !(is_silent_now && last_frame_was_silent);

    if (display_is_on && should_update_display)
    {
      const int left_right_height =
          debug_info_mode ? DEBUG_L_R_HEIGHT : L_R_HEIGHT;
      const int sum_diff_height =
          debug_info_mode ? DEBUG_S_D_HEIGHT : S_D_HEIGHT;
      const int row2_offset =
          debug_info_mode ? DEBUG_BLOCK_ROW2_OFF : BLOCK_ROW2_OFF;
      create_bar(final_vu_db_ch0, display_peak_ch0);
      send_bar(new_display_mode ? 0 : 20,
               new_display_mode ? NEW_L_BAR_Y : left_right_height + BLOCK_ROW1_OFF);
      create_bar(final_vu_db_ch1, display_peak_ch1);
      send_bar(new_display_mode ? 0 : 20,
               new_display_mode ? NEW_R_BAR_Y : left_right_height + row2_offset);
      if (!new_display_mode)
      {
        create_bar(final_vu_db_sum, display_peak_sum);
        send_bar(20, sum_diff_height + BLOCK_ROW1_OFF);
        create_bar(final_vu_db_diff, display_peak_diff);
        send_bar(20, sum_diff_height + row2_offset);
      }
    }

    /*
    if (debug_info_mode && should_update_display)
    {
      Serial.print(raw_rms_ch0);
      Serial.print(',');
      Serial.print(final_vu_db_ch0);
      Serial.print(',');
      Serial.print(display_peak_ch0);
      Serial.print('\t');
      Serial.print(raw_rms_ch1);
      Serial.print(',');
      Serial.print(final_vu_db_ch1);
      Serial.print(',');
      Serial.print(display_peak_ch1);
      Serial.print('\t');
      Serial.println(frame_work_percent);
    }
    */

    if (debug_info_mode && display_is_on && should_update_display)
    {
      draw_audio_metrics(new_display_mode ? 0 : 20,
                         new_display_mode ? NEW_METRICS_Y : DEBUG_METRICS_Y,
                         raw_rms_ch0, final_vu_db_ch0, display_peak_ch0,
                         raw_rms_ch1, final_vu_db_ch1, display_peak_ch1,
                         frame_work_percent);
    }

    // compute cpu usage once per second
    if (display_is_on && should_update_display)
    {      
      static uint32_t last_report = 0;
      uint32_t now = millis();
      if (now - last_report >= 1000)
      {
        last_report = now;
        frame_work_percent = static_cast<uint32_t>(
            (static_cast<uint64_t>(frame_work_total_us) * 100 + 500000) / 1000000);
        // Serial.print(frame_work_percent);
        // Serial.println('%');
        frame_work_total_us = 0;
      }
    // account for all loop, will show up next loop run
    frame_work_total_us += micros() - reading0;  
    }

    last_frame_was_silent = is_silent_now;
  }

  if (debug_info_mode && display_is_on && debug_stats_dirty)
  {
    char header[64];
    char left[64];
    char right[64];
    char relative_left[64];
    char relative_right[64];
    char bottom_line[64];
    const bool over_max =
        debug_stats_exceed_max_13_db(latest_debug_stats);
    const bool under_min =
        debug_stats_below_min_35_db(latest_debug_stats);
    bool bottom_line_is_warning = false;
    if (over_max)
    {
      bottom_line_is_warning = true;
      if (over_range_warning_visible)
        snprintf(bottom_line, sizeof(bottom_line),
                 "OVER MAX 13Db. Reduce Input signal.");
      else
        bottom_line[0] = '\0';
    }
    else if (under_min)
    {
      bottom_line_is_warning = true;
      snprintf(bottom_line, sizeof(bottom_line),
               "Signal under -35 dB, readings may not be valid.");
    }
    else
    {
      char sum_db[8];
      char difference_db[8];
      format_debug_db(sum_db, sizeof(sum_db), latest_sum_db);
      format_debug_db(difference_db, sizeof(difference_db), latest_difference_db);
      snprintf(bottom_line, sizeof(bottom_line),
               "SUM %s dB    DIFF %s dB", sum_db, difference_db);
    }
    build_debug_stats_lines(header, left, right, relative_left, relative_right);
    draw_debug_stats(header, left, right, relative_left, relative_right,
                     bottom_line, bottom_line_is_warning, DEBUG_STATS_Y);
    debug_stats_dirty = false;
  }
}
