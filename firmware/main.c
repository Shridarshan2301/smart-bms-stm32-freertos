#include "main.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>
#include <stdint.h>

#ifndef TEMP_ADC_Pin
#define TEMP_ADC_Pin            GPIO_PIN_0
#define TEMP_ADC_GPIO_Port      GPIOA
#endif
#define BMS_MAIN_GATE_Pin       GPIO_PIN_3

#ifndef FAULT_INJECT_BTN_Pin
#define FAULT_INJECT_BTN_Pin    GPIO_PIN_13
#define FAULT_INJECT_BTN_GPIO_Port GPIOC
#endif

#define CELL_SOC_CUTOFF_PERCENT         0.0f
#define CELL_OVERCURRENT_TRIP_A         1.20f
#define CELL_OVERTEMP_TRIP_C            45.0f
#define SOH_PULSE_INTERVAL_MS           30000U

#define BMS_WDG_ENABLE                  1
#define BMS_WDG_TIMEOUT_MS              1000U
#define BMS_WDG_TASK_TIMEOUT_MS         500U
#define BMS_WDG_GRACE_MS                3000U
#define BMS_WDG_TEST_HOOK               1
#define BMS_SWITCH_DEADTIME_MS          5U
#define BMS_R0_FIXTURE_MOHM             0.0f
#define BMS_PATH_COMP_MOHM              0.0f
#define BMS_PULSE_REPEATS               3U

#define BMS_CAP_MIN_DSOC                0.02f
#define BMS_CAP_MIN_AH                  0.05f
#define BMS_CAP_PLAUSIBLE_MIN_PCT       20.0f
#define BMS_CAP_FULL_START_SOC          0.90f

#define TELEMETRY_PERIOD_MS             50U
#define TELEMETRY_DT_S                  0.05f
#define DEBOUNCE_UV_SAMPLES             3U
#define SETTLE_SAMPLES_AFTER_SWITCH     2U
#define SENSOR_FAIL_LIMIT               5U
#define TELEMETRY_STALE_MS              500U

#define BMS_INA219_CELL_ON_IN_PLUS      1
#define BMS_FAILSAFE_ON_NTC_FAULT       1
#define BMS_SIM_SENSOR                  0
#define BMS_BENCH_NO_UV_CUTOFF          0
#define BMS_BENCH_NO_TEMP_TRIP          0
#define BMS_ENABLE_BOOT_SURVEY          1
#define BMS_UART_LOG                    1
#define BMS_UART_MIRROR_CAN             0
#define BMS_OWN_EXTI1_ISR               0

#define FAULT_OVERCURRENT               0x01U
#define FAULT_OVERTEMP                  0x02U
#define FAULT_UNDERVOLT                 0x04U
#define FAULT_LOW_SOC                   0x08U
#define FAULT_INJECTED                  0x10U
#define FAULT_SENSOR                    0x20U
#define FAULT_ALL_DEPLETED              0x40U
#define FAULT_REASON_MASK               (FAULT_UNDERVOLT | FAULT_LOW_SOC | FAULT_INJECTED)
#define FAULT_REASON_HOLD_MS            3000U

typedef enum {
    BMS_STATE_BOOT_SAFE = 0,
    BMS_STATE_BATT1_ACTIVE,
    BMS_STATE_BATT2_ACTIVE,
    BMS_STATE_BATT3_ACTIVE,
    BMS_STATE_FAULT_ISOLATED
} BMS_State_t;

typedef struct {
    float       bus_voltage_V;
    float       load_current_A;
    float       cell_temp_C;
    float       soc_percent;
    float       soh_percent;
    float       r0_mOhm;
    float       soh_rel_percent;
    uint8_t     active_battery_id;
    uint8_t     balancing_mask;
    BMS_State_t system_state;
} BMS_Telemetry_t;

typedef struct {
    BMS_Telemetry_t t;
    uint32_t sample_seq;
    uint32_t sample_epoch;
    uint32_t switch_epoch;
    uint32_t last_sample_ms;
    uint32_t last_failover_ms;
    uint8_t  fault_flags;
    uint8_t  sensor_ok;
    uint8_t  temp_ok;
    float    cell_v[3];
} BMS_Shared_t;

ADC_HandleTypeDef  hadc1;
DMA_HandleTypeDef  hdma_adc1;
I2C_HandleTypeDef  hi2c1;
SPI_HandleTypeDef  hspi2;
TIM_HandleTypeDef  htim2;
UART_HandleTypeDef huart2;

osThreadId telemetryTaskHandle;
osThreadId arbitrationTaskHandle;
osThreadId canTaskHandle;
osMutexId  g_bmsMutex;
osMutexId  g_uartMutex;

static BMS_Shared_t g_bms;
static volatile uint8_t  g_can_int_flag;
static volatile uint16_t g_stack_free[3];

#define BMS_MAYBE_UNUSED __attribute__((unused))

static inline float clampf(float x, float lo, float hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }

#ifndef GATE_BATT1_Pin
#define GATE_BATT1_Pin          GPIO_PIN_0
#endif
#ifndef GATE_BATT2_Pin
#define GATE_BATT2_Pin          GPIO_PIN_1
#endif
#ifndef GATE_BATT3_Pin
#define GATE_BATT3_Pin          GPIO_PIN_2
#endif
#ifndef PULSE_DIAG_Pin
#define PULSE_DIAG_Pin          GPIO_PIN_4
#endif
#ifndef BAL_BATT1_Pin
#define BAL_BATT1_Pin           GPIO_PIN_5
#endif
#ifndef BAL_BATT2_Pin
#define BAL_BATT2_Pin           GPIO_PIN_4
#endif
#ifndef CAN_CS_Pin
#define CAN_CS_Pin              GPIO_PIN_12
#define CAN_CS_GPIO_Port        GPIOB
#endif
#ifndef CAN_INT_Pin
#define CAN_INT_Pin             GPIO_PIN_1
#define CAN_INT_GPIO_Port       GPIOB
#endif

#define CELL_NOMINAL_CAPACITY_AH        3.0f
#define CELL_UNDERVOLT_CUTOFF_V         2.70f

#define INA219_ADDR                     (0x40U << 1)
#define INA219_SHUNT_RESISTOR_OHMS      0.1f
#define INA219_TIMEOUT_MS               5U

#define SOH_MIN_DELTA_I_A               0.08f
#define SOH_PULSE_DURATION_MS           20U

#define NTC_R_FIXED_OHMS                10000.0f
#define NTC_R0_OHMS                     10000.0f
#define NTC_BETA_K                      3950.0f
#define NTC_T0_KELVIN                   298.15f
#define NTC_ADC_RAIL_MARGIN             30U
#define BMS_NTC_FIXED_ON_TOP            1

#define BAL_START_DELTA_V               0.035f
#define BAL_STOP_DELTA_V                0.010f

#define CAN_ID_TELEMETRY_PUB            0x101U
#define CAN_ID_DIAG_REQUEST             0x7E0U
#define CAN_ID_DIAG_RESPONSE            0x7E8U

typedef struct { uint32_t id; uint8_t dlc; uint8_t data[8]; } CAN_Message_t;

typedef struct {
    float soc, V_rc;
    float P[2][2], Q[2][2];
    float R, R0, R1, C1;
    float Capacity_Ah;
} EKF_t;

static HAL_StatusTypeDef INA219_Init(I2C_HandleTypeDef *hi2c)
{
    const uint8_t cfg[2] = { 0x39U, 0x9FU };
    return HAL_I2C_Mem_Write(hi2c, INA219_ADDR, 0x00U, I2C_MEMADD_SIZE_8BIT, (uint8_t *)cfg, 2U, INA219_TIMEOUT_MS);
}

static HAL_StatusTypeDef INA219_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t *out)
{
    uint8_t b[2];
    if (HAL_I2C_Mem_Read(hi2c, INA219_ADDR, reg, I2C_MEMADD_SIZE_8BIT, b, 2U, INA219_TIMEOUT_MS) != HAL_OK) { return HAL_ERROR; }
    *out = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    return HAL_OK;
}

static float INA219_ReadBusVoltage(I2C_HandleTypeDef *hi2c)
{
    uint16_t raw;
    if (INA219_ReadReg(hi2c, 0x02U, &raw) != HAL_OK) { return NAN; }
    if ((raw & 0x0001U) != 0U) { return NAN; }
    return (float)(raw >> 3) * 0.004f;
}

static float INA219_ReadCurrent(I2C_HandleTypeDef *hi2c)
{
    uint16_t raw;
    if (INA219_ReadReg(hi2c, 0x01U, &raw) != HAL_OK) { return NAN; }
    const int16_t s = (int16_t)raw;
    if ((s == 32767) || (s == -32768)) { return NAN; }
    return ((float)s * 10.0e-6f) / INA219_SHUNT_RESISTOR_OHMS;
}

#define MCP_CMD_RESET       0xC0U
#define MCP_CMD_READ        0x03U
#define MCP_CMD_WRITE       0x02U
#define MCP_CMD_BITMOD      0x05U
#define MCP_CMD_RTS_TXB0    0x81U
#define MCP_CMD_READ_RXB0   0x90U
#define MCP_CMD_READ_RXB1   0x94U
#define MCP_REG_CANSTAT     0x0EU
#define MCP_REG_CANCTRL     0x0FU
#define MCP_REG_CNF3        0x28U
#define MCP_REG_CNF2        0x29U
#define MCP_REG_CNF1        0x2AU
#define MCP_REG_CANINTE     0x2BU
#define MCP_REG_CANINTF     0x2CU
#define MCP_REG_TXB0CTRL    0x30U
#define MCP_REG_TXB0SIDH    0x31U
#define MCP_REG_RXB0CTRL    0x60U
#define MCP_REG_RXB1CTRL    0x70U

static void MCP_Select(void)   { HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_RESET); }
static void MCP_Deselect(void) { HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_SET); }

static HAL_StatusTypeDef MCP_WriteRegs(SPI_HandleTypeDef *hspi, uint8_t reg, const uint8_t *data, uint8_t n)
{
    const uint8_t hdr[2] = { MCP_CMD_WRITE, reg };
    MCP_Select();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, (uint8_t *)hdr, 2U, 10U);
    if (st == HAL_OK) { st = HAL_SPI_Transmit(hspi, (uint8_t *)data, n, 10U); }
    MCP_Deselect();
    return st;
}

static HAL_StatusTypeDef MCP_ReadRegs(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t *data, uint8_t n)
{
    const uint8_t hdr[2] = { MCP_CMD_READ, reg };
    MCP_Select();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, (uint8_t *)hdr, 2U, 10U);
    if (st == HAL_OK) { st = HAL_SPI_Receive(hspi, data, n, 10U); }
    MCP_Deselect();
    return st;
}

static HAL_StatusTypeDef MCP_WriteReg(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t v) { return MCP_WriteRegs(hspi, reg, &v, 1U); }

static HAL_StatusTypeDef MCP2515_Init(SPI_HandleTypeDef *hspi)
{
    MCP_Deselect();
    const uint8_t rst = MCP_CMD_RESET;
    MCP_Select();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, (uint8_t *)&rst, 1U, 10U);
    MCP_Deselect();
    if (st != HAL_OK) { return HAL_ERROR; }
    HAL_Delay(10);

    const uint8_t cnf[3] = { 0x82U, 0x90U, 0x00U };
    if (MCP_WriteRegs(hspi, MCP_REG_CNF3, cnf, 3U) != HAL_OK) { return HAL_ERROR; }
    uint8_t back[3] = { 0, 0, 0 };
    if (MCP_ReadRegs(hspi, MCP_REG_CNF3, back, 3U) != HAL_OK) { return HAL_ERROR; }
    if ((back[0] != cnf[0]) || (back[1] != cnf[1]) || (back[2] != cnf[2])) { return HAL_ERROR; }

    if (MCP_WriteReg(hspi, MCP_REG_RXB0CTRL, 0x60U) != HAL_OK) { return HAL_ERROR; }
    if (MCP_WriteReg(hspi, MCP_REG_RXB1CTRL, 0x60U) != HAL_OK) { return HAL_ERROR; }
    if (MCP_WriteReg(hspi, MCP_REG_CANINTE, 0x03U) != HAL_OK)  { return HAL_ERROR; }
    if (MCP_WriteReg(hspi, MCP_REG_CANINTF, 0x00U) != HAL_OK)  { return HAL_ERROR; }
    if (MCP_WriteReg(hspi, MCP_REG_CANCTRL, 0x00U) != HAL_OK)  { return HAL_ERROR; }
    HAL_Delay(2);
    uint8_t stat = 0xFFU;
    if (MCP_ReadRegs(hspi, MCP_REG_CANSTAT, &stat, 1U) != HAL_OK) { return HAL_ERROR; }
    return ((stat & 0xE0U) == 0x00U) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef MCP2515_Transmit(SPI_HandleTypeDef *hspi, const CAN_Message_t *m)
{
    uint8_t ctrl = 0xFFU;
    uint32_t t0 = HAL_GetTick();
    do {
        if (MCP_ReadRegs(hspi, MCP_REG_TXB0CTRL, &ctrl, 1U) != HAL_OK) { return HAL_ERROR; }
        if ((ctrl & 0x08U) == 0U) { break; }
    } while ((HAL_GetTick() - t0) < 5U);
    if ((ctrl & 0x08U) != 0U) { return HAL_BUSY; }

    uint8_t buf[13];
    const uint8_t n = (m->dlc > 8U) ? 8U : m->dlc;
    buf[0] = (uint8_t)((m->id >> 3) & 0xFFU);
    buf[1] = (uint8_t)((m->id & 0x07U) << 5);
    buf[2] = 0U; buf[3] = 0U;
    buf[4] = n;
    for (uint8_t i = 0; i < n; i++) { buf[5U + i] = m->data[i]; }
    if (MCP_WriteRegs(hspi, MCP_REG_TXB0SIDH, buf, (uint8_t)(5U + n)) != HAL_OK) { return HAL_ERROR; }

    const uint8_t rts = MCP_CMD_RTS_TXB0;
    MCP_Select();
    const HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, (uint8_t *)&rts, 1U, 10U);
    MCP_Deselect();
    return st;
}

static uint8_t MCP2515_Receive(SPI_HandleTypeDef *hspi, CAN_Message_t *m)
{
    uint8_t flags = 0;
    if (MCP_ReadRegs(hspi, MCP_REG_CANINTF, &flags, 1U) != HAL_OK) { return 0U; }
    uint8_t cmd;
    if ((flags & 0x01U) != 0U)      { cmd = MCP_CMD_READ_RXB0; }
    else if ((flags & 0x02U) != 0U) { cmd = MCP_CMD_READ_RXB1; }
    else                            { return 0U; }

    uint8_t hdr[5] = { 0, 0, 0, 0, 0 };
    uint8_t data[8] = { 0 };
    MCP_Select();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(hspi, &cmd, 1U, 10U);
    if (st == HAL_OK) { st = HAL_SPI_Receive(hspi, hdr, 5U, 10U); }
    const uint8_t n = ((hdr[4] & 0x0FU) > 8U) ? 8U : (uint8_t)(hdr[4] & 0x0FU);
    if ((st == HAL_OK) && (n > 0U)) { st = HAL_SPI_Receive(hspi, data, n, 10U); }
    MCP_Deselect();
    if (st != HAL_OK) { return 0U; }
    if ((hdr[1] & 0x08U) != 0U) { return 1U; }

    m->id  = ((uint32_t)hdr[0] << 3) | ((uint32_t)hdr[1] >> 5);
    m->dlc = n;
    for (uint8_t i = 0; i < 8U; i++) { m->data[i] = (i < n) ? data[i] : 0U; }
    return 1U;
}

static uint8_t MCP2515_CheckInterrupt(void)
{
    return (HAL_GPIO_ReadPin(CAN_INT_GPIO_Port, CAN_INT_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

static volatile uint8_t  s_pulse_active;
static uint32_t          s_pulse_t0;
static uint8_t           s_bal_mask;

static uint32_t Cycles_Per_Ms(void) { return SystemCoreClock / 1000U; }

static void BMS_Power_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    HAL_GPIO_WritePin(GPIOC, PULSE_DIAG_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, BAL_BATT1_Pin | BAL_BATT2_Pin, GPIO_PIN_RESET);
    s_pulse_active = 0U; s_bal_mask = 0U;
}

static void BMS_Trigger_SoH_Pulse(void)
{
    s_pulse_t0 = DWT->CYCCNT;
    s_pulse_active = 1U;
    HAL_GPIO_WritePin(GPIOC, PULSE_DIAG_Pin, GPIO_PIN_SET);
}

static void BMS_SoH_Pulse_Finish(void)
{
    if (!s_pulse_active) { HAL_GPIO_WritePin(GPIOC, PULSE_DIAG_Pin, GPIO_PIN_RESET); return; }
    const uint32_t want = SOH_PULSE_DURATION_MS * Cycles_Per_Ms();
    while ((uint32_t)(DWT->CYCCNT - s_pulse_t0) < want) { }
    HAL_GPIO_WritePin(GPIOC, PULSE_DIAG_Pin, GPIO_PIN_RESET);
    s_pulse_active = 0U;
}

static void BMS_SoH_Pulse_Watchdog(void)
{
    if (s_pulse_active && ((uint32_t)(DWT->CYCCNT - s_pulse_t0) > (2U * SOH_PULSE_DURATION_MS * Cycles_Per_Ms()))) {
        HAL_GPIO_WritePin(GPIOC, PULSE_DIAG_Pin, GPIO_PIN_RESET);
        s_pulse_active = 0U;
    }
}

static void BMS_RunCellBalancing(float v_cell1, float v_cell2)
{
    if ((v_cell1 < 1.0f) || (v_cell2 < 1.0f)) { s_bal_mask = 0U; }
    else {
        const float d = v_cell1 - v_cell2;
        if (s_bal_mask == 0U) {
            if (d > BAL_START_DELTA_V)       { s_bal_mask = 1U; }
            else if (d < -BAL_START_DELTA_V) { s_bal_mask = 2U; }
        } else if (s_bal_mask == 1U) {
            if (d < BAL_STOP_DELTA_V)  { s_bal_mask = 0U; }
        } else {
            if (d > -BAL_STOP_DELTA_V) { s_bal_mask = 0U; }
        }
    }
    HAL_GPIO_WritePin(GPIOB, BAL_BATT1_Pin, (s_bal_mask == 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, BAL_BATT2_Pin, (s_bal_mask == 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint8_t BMS_GetBalancingMask(void) { return s_bal_mask; }

static float BMS_ReadTemperature_C(ADC_HandleTypeDef *hadc)
{
    uint32_t acc = 0;
    for (uint8_t i = 0; i < 8U; i++) {
        if (HAL_ADC_Start(hadc) != HAL_OK) { return NAN; }
        if (HAL_ADC_PollForConversion(hadc, 5) != HAL_OK) { (void)HAL_ADC_Stop(hadc); return NAN; }
        acc += HAL_ADC_GetValue(hadc);
        (void)HAL_ADC_Stop(hadc);
    }
    const float raw = (float)acc / 8.0f;
    if ((raw < (float)NTC_ADC_RAIL_MARGIN) || (raw > (4095.0f - (float)NTC_ADC_RAIL_MARGIN))) { return NAN; }

#if BMS_NTC_FIXED_ON_TOP
    const float r_ntc = NTC_R_FIXED_OHMS * raw / (4095.0f - raw);
#else
    const float r_ntc = NTC_R_FIXED_OHMS * (4095.0f - raw) / raw;
#endif
    const float inv_t = (1.0f / NTC_T0_KELVIN) + (logf(r_ntc / NTC_R0_OHMS) / NTC_BETA_K);
    return (1.0f / inv_t) - 273.15f;
}

static float EKF_GetSingleCellOCV(float soc)
{
    soc = clampf(soc, 0.0f, 1.0f);
    return 3.05f + 1.10f * soc + 0.05f * logf(soc + 0.01f);
}

static float EKF_Get_dOCV_dSoC(float soc)
{
    soc = clampf(soc, 0.0f, 1.0f);
    return 1.10f + (0.05f / (soc + 0.01f));
}

static float EKF_InvertOCV(float v_ocv)
{
    float lo = 0.0f, hi = 1.0f;
    if (v_ocv <= EKF_GetSingleCellOCV(lo)) { return 0.0f; }
    if (v_ocv >= EKF_GetSingleCellOCV(hi)) { return 1.0f; }
    for (uint8_t i = 0; i < 24U; i++) {
        const float mid = 0.5f * (lo + hi);
        if (EKF_GetSingleCellOCV(mid) < v_ocv) { lo = mid; } else { hi = mid; }
    }
    return 0.5f * (lo + hi);
}

static void EKF_Init(EKF_t *ekf, float initial_soc, float capacity_Ah)
{
    memset(ekf, 0, sizeof(*ekf));
    ekf->soc  = clampf(initial_soc, 0.0f, 1.0f);
    ekf->V_rc = 0.0f;
    ekf->P[0][0] = 0.05f;   ekf->P[1][1] = 0.01f;
    ekf->Q[0][0] = 1.0e-7f; ekf->Q[1][1] = 1.0e-5f;
    ekf->R   = 2.5e-3f;
    ekf->R0  = 0.040f;
    ekf->R1  = 0.025f;
    ekf->C1  = 1200.0f;
    ekf->Capacity_Ah = capacity_Ah;
}

static void EKF_Update(EKF_t *ekf, float current_A, float voltage_V, float dt)
{
    const float a = expf(-dt / (ekf->R1 * ekf->C1));

    const float soc_p = ekf->soc - (current_A * dt) / (ekf->Capacity_Ah * 3600.0f);
    const float vrc_p = a * ekf->V_rc + ekf->R1 * (1.0f - a) * current_A;
    ekf->P[0][0] = ekf->P[0][0] + ekf->Q[0][0];
    ekf->P[1][1] = (a * a) * ekf->P[1][1] + ekf->Q[1][1];

    const float v_hat = EKF_GetSingleCellOCV(soc_p) - current_A * ekf->R0 - vrc_p;
    const float y     = voltage_V - v_hat;
    const float H0    = EKF_Get_dOCV_dSoC(soc_p);
    const float H1    = -1.0f;
    float S = H0 * H0 * ekf->P[0][0] + H1 * H1 * ekf->P[1][1] + ekf->R;
    if (S < 1.0e-9f) { S = 1.0e-9f; }
    const float K0 = (ekf->P[0][0] * H0) / S;
    const float K1 = (ekf->P[1][1] * H1) / S;

    ekf->soc  = clampf(soc_p + K0 * y, 0.0f, 1.0f);
    ekf->V_rc = vrc_p + K1 * y;
    ekf->P[0][0] = (1.0f - K0 * H0) * ekf->P[0][0];
    ekf->P[1][1] = (1.0f - K1 * H1) * ekf->P[1][1];
    if (ekf->P[0][0] < 1.0e-9f) { ekf->P[0][0] = 1.0e-9f; }
    if (ekf->P[1][1] < 1.0e-9f) { ekf->P[1][1] = 1.0e-9f; }
}

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
static void Heartbeat_Init(void);
void Error_Handler(void);

void StartTelemetryTask(void const *argument);
void StartArbitrationTask(void const *argument);
void StartCanBroadcastTask(void const *argument);

static void BMS_Lock(void)   { (void)osMutexWait(g_bmsMutex, osWaitForever); }
static void BMS_Unlock(void) { (void)osMutexRelease(g_bmsMutex); }

static void BMS_Snapshot(BMS_Shared_t *dst)
{
    BMS_Lock();
    *dst = g_bms;
    BMS_Unlock();
}

BMS_MAYBE_UNUSED static char *fmt_str(char *p, const char *s) { while (*s) { *p++ = *s++; } return p; }
BMS_MAYBE_UNUSED static char *fmt_i32(char *p, int32_t v)
{
    char tmp[12]; int n = 0; uint32_t u;
    if (v < 0) { *p++ = '-'; u = (uint32_t)(-(v + 1)) + 1U; } else { u = (uint32_t)v; }
    do { tmp[n++] = (char)('0' + (u % 10U)); u /= 10U; } while (u != 0U);
    while (n > 0) { *p++ = tmp[--n]; }
    return p;
}
BMS_MAYBE_UNUSED static char *fmt_fixed(char *p, float v, uint8_t dec)
{
    int32_t scale = 1; for (uint8_t i = 0; i < dec; i++) { scale *= 10; }
    int32_t s = (int32_t)lroundf(v * (float)scale);
    if (s < 0) { *p++ = '-'; s = -s; }
    p = fmt_i32(p, s / scale);
    if (dec) {
        *p++ = '.';
        int32_t frac = s % scale;
        for (int32_t d = scale / 10; d > 0; d /= 10) { *p++ = (char)('0' + (frac / d) % 10); }
    }
    return p;
}
BMS_MAYBE_UNUSED static char *fmt_na(char *p, float v, uint8_t dec)
{
    return (v < 0.0f) ? fmt_str(p, "n/a") : fmt_fixed(p, v, dec);
}

BMS_MAYBE_UNUSED static void UART_Write(const char *buf, uint16_t len)
{
#if (BMS_UART_LOG || BMS_UART_MIRROR_CAN)
    if (osKernelRunning()) { (void)osMutexWait(g_uartMutex, osWaitForever); }
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 50U);
    if (osKernelRunning()) { (void)osMutexRelease(g_uartMutex); }
#else
    (void)buf; (void)len;
#endif
}

BMS_MAYBE_UNUSED static void UART_MirrorFrame(const CAN_Message_t *m)
{
#if BMS_UART_MIRROR_CAN
    static const char hx[] = "0123456789ABCDEF";
    char b[32]; char *p = b;
    *p++ = 't';
    *p++ = hx[(m->id >> 8) & 0xF]; *p++ = hx[(m->id >> 4) & 0xF]; *p++ = hx[m->id & 0xF];
    *p++ = hx[m->dlc & 0xF];
    for (uint8_t i = 0; i < m->dlc && i < 8U; i++) { *p++ = hx[m->data[i] >> 4]; *p++ = hx[m->data[i] & 0xF]; }
    *p++ = '\r';
    UART_Write(b, (uint16_t)(p - b));
#else
    (void)m;
#endif
}

static HAL_StatusTypeDef Sample_VI(float *v_cell, float *i_a)
{
#if BMS_SIM_SENSOR
    *v_cell = 3.90f;
    *i_a    = 0.370f;
    return HAL_OK;
#endif
    const float v_bus = INA219_ReadBusVoltage(&hi2c1);
    const float i     = INA219_ReadCurrent(&hi2c1);
    if (isnan(v_bus) || isnan(i)) { return HAL_ERROR; }
#if BMS_INA219_CELL_ON_IN_PLUS
    *v_cell = v_bus + i * INA219_SHUNT_RESISTOR_OHMS;
#else
    *v_cell = v_bus;
#endif
    *i_a = i;
    return HAL_OK;
}

static void I2C1_BusRecovery(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &g);
    for (volatile uint32_t k = 0; k < 2000U; k++) { }

    for (uint8_t n = 0; n < 9U; n++) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) { break; }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile uint32_t k = 0; k < 1000U; k++) { }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile uint32_t k = 0; k < 1000U; k++) { }
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile uint32_t k = 0; k < 1000U; k++) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile uint32_t k = 0; k < 1000U; k++) { }

    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= (uint32_t)~I2C_CR1_SWRST;
}

static void INA219_Recover(void)
{
    (void)HAL_I2C_DeInit(&hi2c1);
    I2C1_BusRecovery();
    (void)HAL_I2C_Init(&hi2c1);
    (void)INA219_Init(&hi2c1);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_SPI2_Init();
    MX_TIM2_Init();
    MX_ADC1_Init();
    MX_USART2_UART_Init();
    BMS_Power_Init();
    Heartbeat_Init();
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)"\r\nBMS: init done\r\n", 18U, 100U);
    if ((RCC->CSR & RCC_CSR_IWDGRSTF) != 0U) {
        const char *w = "BMS: *** WATCHDOG RESET - a task had frozen, cells were disconnected ***\r\n";
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)w, (uint16_t)strlen(w), 100U);
    }
    RCC->CSR |= RCC_CSR_RMVF;

    memset(&g_bms, 0, sizeof(g_bms));
    g_bms.t.system_state = BMS_STATE_BOOT_SAFE;
    g_bms.t.soh_percent  = -1.0f;
    g_bms.t.r0_mOhm      = -1.0f;
    g_bms.t.soh_rel_percent = -1.0f;
    g_bms.sensor_ok      = 1;
    g_bms.temp_ok        = 1;

    osMutexDef(bmsMutex);
    g_bmsMutex = osMutexCreate(osMutex(bmsMutex));
    osMutexDef(uartMutex);
    g_uartMutex = osMutexCreate(osMutex(uartMutex));
    if ((g_bmsMutex == NULL) || (g_uartMutex == NULL)) { Error_Handler(); }

    osThreadDef(TelemetryTask,   StartTelemetryTask,    osPriorityNormal,      0, 512);
    osThreadDef(ArbitrationTask, StartArbitrationTask,  osPriorityHigh,        0, 384);
    osThreadDef(CanTask,         StartCanBroadcastTask, osPriorityBelowNormal, 0, 256);
    telemetryTaskHandle   = osThreadCreate(osThread(TelemetryTask),   NULL);
    arbitrationTaskHandle = osThreadCreate(osThread(ArbitrationTask), NULL);
    canTaskHandle         = osThreadCreate(osThread(CanTask),         NULL);
    if ((telemetryTaskHandle == NULL) || (arbitrationTaskHandle == NULL) || (canTaskHandle == NULL)) { Error_Handler(); }

    (void)HAL_UART_Transmit(&huart2, (uint8_t *)"BMS: tasks created\r\n", 20U, 100U);

    osKernelStart();
    while (1) { }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 8;
    RCC_OscInitStruct.PLL.PLLN            = 168;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ            = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { Error_Handler(); }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GATE_BATT1_Pin | GATE_BATT2_Pin | GATE_BATT3_Pin | PULSE_DIAG_Pin | BMS_MAIN_GATE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, BAL_BATT1_Pin | BAL_BATT2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_SET);

    g.Pin = GATE_BATT1_Pin | GATE_BATT2_Pin | GATE_BATT3_Pin | PULSE_DIAG_Pin | BMS_MAIN_GATE_Pin;
    g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);

    g.Pin = BAL_BATT1_Pin | BAL_BATT2_Pin;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin = CAN_CS_Pin; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(CAN_CS_GPIO_Port, &g);

    g.Pin = CAN_INT_Pin; g.Mode = GPIO_MODE_IT_FALLING; g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(CAN_INT_GPIO_Port, &g);
#if BMS_OWN_EXTI1_ISR
    HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
#endif

    g.Pin = FAULT_INJECT_BTN_Pin; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(FAULT_INJECT_BTN_GPIO_Port, &g);

    g.Pin = TEMP_ADC_Pin; g.Mode = GPIO_MODE_ANALOG; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(TEMP_ADC_GPIO_Port, &g);
}

static void MX_I2C1_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    I2C1_BusRecovery();

    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_OD; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);

    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 100000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) { Error_Handler(); }
}

static void MX_SPI2_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &g);

    hspi2.Instance               = SPI2;
    hspi2.Init.Mode              = SPI_MODE_MASTER;
    hspi2.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi2.Init.NSS               = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial     = 10;
    if (HAL_SPI_Init(&hspi2) != HAL_OK) { Error_Handler(); }
}

static void MX_TIM2_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};
    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 84 - 1;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 1000 - 1;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) { Error_Handler(); }

    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) { Error_Handler(); }
}

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    __HAL_RCC_ADC1_CLK_ENABLE();

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) { Error_Handler(); }

    sConfig.Channel      = ADC_CHANNEL_0;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
}

static void MX_USART2_UART_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);

    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) { Error_Handler(); }
}

static void BMS_SelectCell(uint8_t id)
{
    HAL_GPIO_WritePin(GPIOC, GATE_BATT1_Pin | GATE_BATT2_Pin | GATE_BATT3_Pin | BMS_MAIN_GATE_Pin, GPIO_PIN_RESET);
    if ((id == 0U) || (id > 3U)) { return; }
    osDelay(BMS_SWITCH_DEADTIME_MS);
    const uint16_t pin = (id == 1U) ? GATE_BATT1_Pin : ((id == 2U) ? GATE_BATT2_Pin : GATE_BATT3_Pin);
    HAL_GPIO_WritePin(GPIOC, pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, BMS_MAIN_GATE_Pin, GPIO_PIN_SET);
}

static volatile uint32_t g_wdg_seen[3];
static volatile uint8_t  g_wdg_active;
static uint32_t          g_wdg_start_ms;
static uint8_t           g_wdg_tripped;

static void WDG_CheckIn(uint8_t task) { g_wdg_seen[task] = osKernelSysTick(); }

static void WDG_Start(void)
{
#if BMS_WDG_ENABLE
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR  = 0x5555U;
    IWDG->PR  = 3U;
    IWDG->RLR = (BMS_WDG_TIMEOUT_MS > 4095U) ? 4095U : (BMS_WDG_TIMEOUT_MS - 1U);
    const uint32_t t0 = HAL_GetTick();
    while ((IWDG->SR != 0U) && ((HAL_GetTick() - t0) < 50U)) { }
    IWDG->KR  = 0xAAAAU;
    IWDG->KR  = 0xCCCCU;
    const uint32_t now = osKernelSysTick();
    for (uint8_t i = 0; i < 3U; i++) { g_wdg_seen[i] = now; }
    g_wdg_start_ms = now;
    g_wdg_active = 1U;
#endif
}

static void WDG_Supervise(uint32_t now)
{
#if BMS_WDG_ENABLE
    if (!g_wdg_active) { return; }
    uint8_t ok = 1U;
    if ((now - g_wdg_start_ms) >= BMS_WDG_GRACE_MS) {
        for (uint8_t i = 0; i < 3U; i++) {
            if ((now - g_wdg_seen[i]) > BMS_WDG_TASK_TIMEOUT_MS) { ok = 0U; }
        }
    }
    if (ok) {
        IWDG->KR = 0xAAAAU;
    } else if (!g_wdg_tripped) {
        g_wdg_tripped = 1U;
        HAL_GPIO_WritePin(GPIOC, GATE_BATT1_Pin | GATE_BATT2_Pin | GATE_BATT3_Pin | PULSE_DIAG_Pin | BMS_MAIN_GATE_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, BAL_BATT1_Pin | BAL_BATT2_Pin, GPIO_PIN_RESET);
        const char *msg = "BMS: WDG task frozen - all switches OPEN, hardware reset follows\r\n";
        UART_Write(msg, (uint16_t)strlen(msg));
    }
#else
    (void)now;
#endif
}

static void Heartbeat_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin = GPIO_PIN_5; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW; g.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &g);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
    (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
}

static void Heartbeat_Update(uint8_t fast)
{
    static uint32_t step = 0;
    const uint32_t n = fast ? 60U : 200U;
    if (++step >= n) { step = 0; }
    const float ph = 6.2831853f * (float)step / (float)n;
    const float b  = 0.5f * (1.0f - cosf(ph));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)(b * b * 999.0f));
}

static void BMS_SetActive(uint8_t id)
{
    BMS_Lock();
    g_bms.switch_epoch++;
    g_bms.last_sample_ms = osKernelSysTick();
    g_bms.t.active_battery_id = id;
    g_bms.t.system_state = (id == 0U) ? BMS_STATE_FAULT_ISOLATED
                                      : (BMS_State_t)((uint8_t)BMS_STATE_BATT1_ACTIVE + (id - 1U));
    BMS_Unlock();
}

static void BMS_Isolate(uint8_t fault_bits)
{
    BMS_SelectCell(0);
    BMS_RunCellBalancing(0.0f, 0.0f);
    BMS_SetActive(0);
    UART_Write("BMS: pack isolated\r\n", 20U);
    BMS_Lock();
    g_bms.fault_flags |= fault_bits;
    g_bms.t.balancing_mask = 0;
    BMS_Unlock();
}

static void BMS_Failover(uint8_t reason_bits)
{
    BMS_Lock();
    const uint8_t next = (uint8_t)(g_bms.t.active_battery_id + 1U);
    g_bms.fault_flags = (uint8_t)((g_bms.fault_flags & ~FAULT_REASON_MASK) | reason_bits);
    g_bms.last_failover_ms = osKernelSysTick();
    BMS_Unlock();

    if (next > 3U) {
        BMS_Isolate(FAULT_ALL_DEPLETED);
    } else {
        BMS_SelectCell(next);
        BMS_SetActive(next);
    }
}

BMS_MAYBE_UNUSED static uint8_t BMS_WaitFreshSamples(uint8_t count, uint32_t timeout_ms, BMS_Shared_t *out)
{
    BMS_Shared_t s;
    BMS_Snapshot(&s);
    const uint32_t seq0 = s.sample_seq, t0 = osKernelSysTick();
    while ((osKernelSysTick() - t0) < timeout_ms) {
        osDelay(10);
        BMS_Snapshot(&s);
        if ((s.sample_epoch == s.switch_epoch) && ((s.sample_seq - seq0) >= count)) { *out = s; return 1; }
    }
    *out = s;
    return 0;
}

static uint8_t Pulse_Once(float *v_pre, float *i_pre, float *v_p, float *i_p)
{
    float sv = 0.0f, si = 0.0f, v, i;
    for (uint8_t k = 0; k < 3U; k++) {
        if (Sample_VI(&v, &i) != HAL_OK) { return 0U; }
        sv += v; si += i;
    }
    *v_pre = sv / 3.0f; *i_pre = si / 3.0f;

    BMS_Trigger_SoH_Pulse();
    osDelay(5U);
    uint8_t ok = 1U;
    sv = 0.0f; si = 0.0f;
    for (uint8_t k = 0; k < 3U; k++) {
        if (Sample_VI(&v, &i) != HAL_OK) { ok = 0U; break; }
        sv += v; si += i;
    }
    BMS_SoH_Pulse_Finish();
    if (!ok) { return 0U; }
    *v_p = sv / 3.0f; *i_p = si / 3.0f;
    return 1U;
}

static uint8_t BMS_Execute_SoH_PulseTest(EKF_t *ekf, float *r0_out)
{
    float rt[BMS_PULSE_REPEATS];
    uint8_t n = 0U;

    BMS_Lock(); const uint32_t epoch0 = g_bms.switch_epoch; BMS_Unlock();

    for (uint8_t k = 0; k < BMS_PULSE_REPEATS; k++) {
        float vpre, ipre, vp, ip;
        if (!Pulse_Once(&vpre, &ipre, &vp, &ip)) { break; }
        const float dI = ip - ipre;
        const float dV = vpre - vp;
        float r_tot = -1.0f;
        if ((dI > SOH_MIN_DELTA_I_A) && (dV > 0.0f)) {
            r_tot = (dV / dI) * 1000.0f;
            rt[n++] = r_tot;
        }
        {   char b[160]; char *p = b;
            p = fmt_str(p, "#PULSE Vpre="); p = fmt_fixed(p, vpre, 3);
            p = fmt_str(p, " Ipre=");       p = fmt_fixed(p, ipre, 3);
            p = fmt_str(p, " Vp=");         p = fmt_fixed(p, vp, 3);
            p = fmt_str(p, " Ip=");         p = fmt_fixed(p, ip, 3);
            p = fmt_str(p, " dV=");         p = fmt_fixed(p, dV, 3);
            p = fmt_str(p, " dI=");         p = fmt_fixed(p, dI, 3);
            p = fmt_str(p, " Rtot_mOhm=");  p = fmt_na(p, r_tot, 0);
            *p++ = '\r'; *p++ = '\n';
            UART_Write(b, (uint16_t)(p - b));
        }
        osDelay(60U);
    }

    BMS_Lock(); const uint32_t epoch1 = g_bms.switch_epoch; BMS_Unlock();
    if ((epoch0 != epoch1) || (n == 0U)) { return 0U; }

    for (uint8_t a = 1U; a < n; a++) {
        const float key = rt[a]; int8_t b2 = (int8_t)a - 1;
        while ((b2 >= 0) && (rt[b2] > key)) { rt[b2 + 1] = rt[b2]; b2--; }
        rt[b2 + 1] = key;
    }
    const float r_tot = (n & 1U) ? rt[n / 2U] : 0.5f * (rt[n / 2U - 1U] + rt[n / 2U]);

    float r0 = r_tot - BMS_R0_FIXTURE_MOHM;
    if (r0 < 0.0f) { r0 = 0.0f; }
    *r0_out = r0;
    ekf->R0 = clampf(r_tot / 1000.0f, 0.02f, 2.0f);

    {   char b[120]; char *p = b;
        p = fmt_str(p, "#RESULT n="); p = fmt_i32(p, n);
        p = fmt_str(p, " Rtot=");     p = fmt_fixed(p, r_tot, 0);
        p = fmt_str(p, " R0=");       p = fmt_fixed(p, r0, 0);
        *p++ = '\r'; *p++ = '\n';
        UART_Write(b, (uint16_t)(p - b));
    }
    return 1U;
}

void StartTelemetryTask(void const *argument)
{
    (void)argument;
    EKF_t ekf;
    uint32_t my_epoch = 0xFFFFFFFFU;
    uint32_t fail_cnt = 0, ntc_fail_cnt = 0, log_div = 0, wake;
    uint32_t next_pulse_ms = 0;
    uint8_t  have_ekf = 0, cal_done = 0;
    float    r0_pub = -1.0f, soh_pub = -1.0f;
    static float r0_base[3] = { -1.0f, -1.0f, -1.0f };
    float    sohrel_pub = -1.0f;

    float    ah_sess = 0.0f, soc_sess0 = 0.0f;
    static float   soh_cap[3]     = { -1.0f, -1.0f, -1.0f };
    static uint8_t cap_latched[3] = { 0U, 0U, 0U };

    EKF_Init(&ekf, 0.8f, CELL_NOMINAL_CAPACITY_AH);
    UART_Write("BMS: telemetry task running\r\n", 29U);
#if BMS_SIM_SENSOR
    UART_Write("BMS: *** SIMULATED SENSOR MODE - values are fake ***\r\n", 55U);
#endif
    if (INA219_Init(&hi2c1) != HAL_OK) { INA219_Recover(); }
    {
        char m[48]; char *p = m;
        const HAL_StatusTypeDef r = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x40U << 1), 2U, 50U);
        p = fmt_str(p, "BMS: INA219 ");
        p = fmt_str(p, (r == HAL_OK) ? "FOUND" : ((r == HAL_BUSY) ? "BUS STUCK" : "NO ACK"));
        p = fmt_str(p, "\r\n");
        UART_Write(m, (uint16_t)(p - m));

        static const char hx2[] = "0123456789ABCDEF";
        char sc[96]; char *q = sc;
        uint8_t found = 0U;
        q = fmt_str(q, "BMS: I2C scan:");
        for (uint16_t a = 1U; a < 128U; a++) {
            if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 1U, 5U) == HAL_OK) {
                *q++ = ' '; *q++ = '0'; *q++ = 'x'; *q++ = hx2[(a >> 4) & 0xFU]; *q++ = hx2[a & 0xFU];
                found++;
                if (found >= 12U) { break; }
            }
        }
        if (found == 0U) { q = fmt_str(q, " none"); }
        q = fmt_str(q, "\r\n");
        UART_Write(sc, (uint16_t)(q - sc));
    }

    wake = osKernelSysTick();
    for (;;) {
        osDelayUntil(&wake, TELEMETRY_PERIOD_MS);
        WDG_CheckIn(0);

        BMS_Lock(); const uint32_t epoch = g_bms.switch_epoch; const uint8_t id = g_bms.t.active_battery_id; BMS_Unlock();

        float v = 0.0f, i = 0.0f;
#if BMS_SIM_SENSOR
        const float temp = 27.0f;
#else
        const float temp = BMS_ReadTemperature_C(&hadc1);
#endif
        uint8_t temp_ok = 0U;
        if (!isnan(temp)) { temp_ok = 1U; }

        if (Sample_VI(&v, &i) != HAL_OK) {
            fail_cnt++;
            if ((fail_cnt % 20U) == 1U) { UART_Write("#I2C FAIL - check INA219 wiring\r\n", 33U); }
            if (fail_cnt >= 2U) { INA219_Recover(); }
            if (fail_cnt >= SENSOR_FAIL_LIMIT) { BMS_Lock(); g_bms.sensor_ok = 0; BMS_Unlock(); }
            osDelay(10);
            continue;
        }
        fail_cnt = 0;

        if ((epoch != my_epoch) || !have_ekf) {
            EKF_Init(&ekf, EKF_InvertOCV(v + i * 0.040f), CELL_NOMINAL_CAPACITY_AH);
            r0_pub = -1.0f; soh_pub = -1.0f; sohrel_pub = -1.0f;
            next_pulse_ms = osKernelSysTick() + 1500U;
            my_epoch = epoch; have_ekf = 1;
            ah_sess = 0.0f; soc_sess0 = ekf.soc;
            cal_done = 0;
            soh_pub = ((id >= 1U) && (id <= 3U)) ? soh_cap[id - 1U] : -1.0f;
        }
        if (id != 0U) { EKF_Update(&ekf, i, v, TELEMETRY_DT_S); }

        if ((id >= 1U) && (id <= 3U)) {
            const uint8_t c = (uint8_t)(id - 1U);
            if (i > 0.0f) { ah_sess += i * TELEMETRY_DT_S / 3600.0f; }
            const float dsoc = soc_sess0 - ekf.soc;
            if (!cap_latched[c]) {
                const float v_oc_est = v + i * BMS_PATH_COMP_MOHM / 1000.0f;
                if ((v_oc_est < CELL_UNDERVOLT_CUTOFF_V) && (soc_sess0 >= BMS_CAP_FULL_START_SOC) && (ah_sess > 0.05f)) {
                    soh_cap[c] = clampf(ah_sess / CELL_NOMINAL_CAPACITY_AH * 100.0f, 0.0f, 100.0f);
                    cap_latched[c] = 1U;
                } else if ((dsoc >= BMS_CAP_MIN_DSOC) && (ah_sess >= BMS_CAP_MIN_AH)) {
                    const float est = (ah_sess / dsoc) / CELL_NOMINAL_CAPACITY_AH * 100.0f;
                    if (est >= BMS_CAP_PLAUSIBLE_MIN_PCT) { soh_cap[c] = clampf(est, 0.0f, 100.0f); }
                }
            }
            soh_pub = soh_cap[c];
        }

        BMS_Lock();
        g_bms.t.bus_voltage_V  = v;
        g_bms.t.load_current_A = i;
        if (temp_ok) { ntc_fail_cnt = 0; g_bms.temp_ok = 1; g_bms.t.cell_temp_C = temp; }
        else if (++ntc_fail_cnt >= SENSOR_FAIL_LIMIT) { g_bms.temp_ok = 0; }
        g_bms.t.soc_percent    = ekf.soc * 100.0f;
        g_bms.t.soh_percent    = soh_pub;
        g_bms.t.r0_mOhm        = r0_pub;
        g_bms.t.soh_rel_percent = sohrel_pub;
        g_bms.sensor_ok        = 1;
        if ((id >= 1U) && (id <= 3U)) { g_bms.cell_v[id - 1U] = v; }
        g_bms.sample_epoch     = epoch;
        g_bms.sample_seq++;
        g_bms.last_sample_ms   = osKernelSysTick();
        const BMS_State_t state = g_bms.t.system_state;
        BMS_Unlock();

        if (((int32_t)(osKernelSysTick() - next_pulse_ms) >= 0) && (state >= BMS_STATE_BATT1_ACTIVE) && (state <= BMS_STATE_BATT3_ACTIVE)) {
            if (BMS_Execute_SoH_PulseTest(&ekf, &r0_pub) && (id >= 1U) && (id <= 3U)) {
                if (!cal_done) {
                    const float rt = ekf.R0;
                    EKF_Init(&ekf, EKF_InvertOCV(v + i * rt), CELL_NOMINAL_CAPACITY_AH);
                    ekf.R0 = rt;
                    ah_sess = 0.0f; soc_sess0 = ekf.soc;
                    cal_done = 1;
                }
                if (r0_base[id - 1U] < 0.0f) { r0_base[id - 1U] = r0_pub; }
                const float rb = fmaxf(r0_base[id - 1U], 1.0f);
                sohrel_pub = clampf(100.0f - (fmaxf(0.0f, r0_pub - rb) / (0.6f * rb)) * 100.0f, 0.0f, 100.0f);
            }
            next_pulse_ms = osKernelSysTick() + SOH_PULSE_INTERVAL_MS;
        }

#if BMS_UART_LOG
        if (++log_div >= 20U) {
            log_div = 0;
            BMS_Shared_t s; BMS_Snapshot(&s);
            char b[200]; char *p = b;
#if BMS_SIM_SENSOR
            p = fmt_str(p, "#SIM ");
#endif
            p = fmt_str(p, "#V=");   p = fmt_fixed(p, s.t.bus_voltage_V, 3);
            p = fmt_str(p, " I=");   p = fmt_fixed(p, s.t.load_current_A, 3);
            p = fmt_str(p, " T=");   p = fmt_fixed(p, s.t.cell_temp_C, 1);
            p = fmt_str(p, " SoC="); p = fmt_fixed(p, s.t.soc_percent, 1);
            p = fmt_str(p, " SoH="); p = fmt_na(p, s.t.soh_percent, 1);
            p = fmt_str(p, " R0=");  p = fmt_na(p, s.t.r0_mOhm, 1);
            p = fmt_str(p, " SoHrel="); p = fmt_na(p, s.t.soh_rel_percent, 1);
            p = fmt_str(p, " BAT="); p = fmt_i32(p, s.t.active_battery_id);
            p = fmt_str(p, " ST=");  p = fmt_i32(p, (int32_t)s.t.system_state);
            p = fmt_str(p, " BAL="); p = fmt_i32(p, s.t.balancing_mask);
            p = fmt_str(p, " FLT="); p = fmt_i32(p, s.fault_flags);
            p = fmt_str(p, " STK="); p = fmt_i32(p, g_stack_free[0]); *p++ = '/'; p = fmt_i32(p, g_stack_free[1]); *p++ = '/'; p = fmt_i32(p, g_stack_free[2]);
            *p++ = '\r'; *p++ = '\n';
            UART_Write(b, (uint16_t)(p - b));
            if ((s.t.active_battery_id == 0U) && (s.t.load_current_A > 0.05f)) {
                const char *lk = "#ISO LEAK: pack isolated but load current > 50 mA - check MOSFET orientation / bypass wire\r\n";
                UART_Write(lk, (uint16_t)strlen(lk));
            }
        }
#else
        (void)log_div;
#endif
#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
        g_stack_free[0] = (uint16_t)uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

void StartArbitrationTask(void const *argument)
{
    (void)argument;
    uint32_t wake, last_seq = 0, settle = 0;
    uint8_t  uv_cnt = 0, soc_cnt = 0, btn_cnt = 0, btn_latched = 0;
    BMS_Shared_t s;

    BMS_SelectCell(0);
    osDelay(300);

#if BMS_ENABLE_BOOT_SURVEY
    for (uint8_t n = 1; n <= 3U; n++) {
        BMS_SelectCell(n);
        BMS_SetActive(n);
        {   char m[24]; char *p = m;
            p = fmt_str(p, "BMS: survey cell "); p = fmt_i32(p, n); p = fmt_str(p, "\r\n");
            UART_Write(m, (uint16_t)(p - m)); }
        if (BMS_WaitFreshSamples(3U, 3000U, &s)) {
            BMS_Lock(); g_bms.cell_v[n - 1U] = s.t.bus_voltage_V; BMS_Unlock();
        }
        BMS_SelectCell(0);
    }
#endif
    BMS_SelectCell(1);
    BMS_SetActive(1);
    settle = SETTLE_SAMPLES_AFTER_SWITCH;
    BMS_Snapshot(&s); last_seq = s.sample_seq;

    WDG_Start();
#if BMS_WDG_ENABLE
    UART_Write("BMS: watchdog started\r\n", 23U);
#endif

    wake = osKernelSysTick();
    for (;;) {
        osDelayUntil(&wake, 10U);
        const uint32_t now = osKernelSysTick();
        WDG_CheckIn(1);
        WDG_Supervise(now);
        BMS_Snapshot(&s);
        if (!g_wdg_tripped) {
            Heartbeat_Update((s.t.system_state == BMS_STATE_FAULT_ISOLATED) ? 1U : 0U);
        } else {
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
        }

        BMS_SoH_Pulse_Watchdog();

        if (HAL_GPIO_ReadPin(FAULT_INJECT_BTN_GPIO_Port, FAULT_INJECT_BTN_Pin) == GPIO_PIN_RESET) {
            if (btn_cnt < 255U) { btn_cnt++; }
        } else { btn_cnt = 0; btn_latched = 0; }
        const uint8_t inject = ((btn_cnt >= 3U) && !btn_latched) ? 1U : 0U;
        if (inject) { btn_latched = 1; }

        if (s.t.system_state == BMS_STATE_FAULT_ISOLATED) {
            BMS_RunCellBalancing(0.0f, 0.0f);
        } else if ((s.t.system_state >= BMS_STATE_BATT1_ACTIVE) && (s.t.system_state <= BMS_STATE_BATT3_ACTIVE)) {

            const uint8_t fresh = ((s.sample_seq != last_seq) && (s.sample_epoch == s.switch_epoch)) ? 1U : 0U;
            uint8_t acted = 0;

            if (!s.sensor_ok || ((s.sample_seq != 0U) && ((now - s.last_sample_ms) > TELEMETRY_STALE_MS))) {
                BMS_Isolate(FAULT_SENSOR); acted = 1;
            }
#if BMS_FAILSAFE_ON_NTC_FAULT
            else if (!s.temp_ok && (s.sample_seq != 0U)) { BMS_Isolate(FAULT_SENSOR); acted = 1; }
#endif
            else if (inject) {
                BMS_Failover(FAULT_INJECTED); acted = 1;
            } else if (fresh) {
                last_seq = s.sample_seq;
                if (settle > 0U) {
                    settle--;
                } else if (s.t.load_current_A > CELL_OVERCURRENT_TRIP_A) {
                    BMS_Isolate(FAULT_OVERCURRENT); acted = 1;
                } else if (!BMS_BENCH_NO_TEMP_TRIP && s.temp_ok && (s.t.cell_temp_C > CELL_OVERTEMP_TRIP_C)) {
                    BMS_Isolate(FAULT_OVERTEMP); acted = 1;
                } else {
#if BMS_BENCH_NO_UV_CUTOFF
                    uv_cnt = 0U; soc_cnt = 0U;
#else
                    const float v_cell_est = s.t.bus_voltage_V + s.t.load_current_A * BMS_PATH_COMP_MOHM / 1000.0f;
                    uv_cnt  = (v_cell_est         < CELL_UNDERVOLT_CUTOFF_V)  ? (uint8_t)(uv_cnt + 1U)  : 0U;
                    soc_cnt = (s.t.soc_percent    < CELL_SOC_CUTOFF_PERCENT)  ? (uint8_t)(soc_cnt + 1U) : 0U;
#endif
                    if (uv_cnt >= DEBOUNCE_UV_SAMPLES)       { BMS_Failover(FAULT_UNDERVOLT); acted = 1; }
                    else if (soc_cnt >= DEBOUNCE_UV_SAMPLES) { BMS_Failover(FAULT_LOW_SOC);  acted = 1; }
                }
            }

            if (acted) {
                uv_cnt = 0; soc_cnt = 0; settle = SETTLE_SAMPLES_AFTER_SWITCH;
                BMS_Snapshot(&s); last_seq = s.sample_seq;
            }

            if (s.t.system_state != BMS_STATE_FAULT_ISOLATED) {
                BMS_RunCellBalancing(s.cell_v[0], s.cell_v[1]);
                const uint8_t mask = BMS_GetBalancingMask();
                BMS_Lock(); g_bms.t.balancing_mask = mask; BMS_Unlock();
            }
        }

        BMS_Lock();
        if (((g_bms.fault_flags & FAULT_REASON_MASK) != 0U) && ((now - g_bms.last_failover_ms) > FAULT_REASON_HOLD_MS)) {
            g_bms.fault_flags &= (uint8_t)~FAULT_REASON_MASK;
        }
        BMS_Unlock();

#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
        g_stack_free[1] = (uint16_t)uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

static void BMS_BuildTelemetryFrame(const BMS_Shared_t *s, CAN_Message_t *m)
{
    const uint16_t cv  = (uint16_t)clampf(s->t.bus_voltage_V * 100.0f + 0.5f, 0.0f, 65535.0f);
    const uint16_t ma  = (uint16_t)clampf(s->t.load_current_A * 1000.0f + 0.5f, 0.0f, 65535.0f);
    const uint8_t  soc = (uint8_t)clampf(s->t.soc_percent + 0.5f, 0.0f, 100.0f);
    const uint8_t  soh = (s->t.soh_percent < 0.0f) ? 0xFFU : (uint8_t)clampf(s->t.soh_percent + 0.5f, 0.0f, 100.0f);
    const uint8_t  r0  = (s->t.r0_mOhm < 0.0f)     ? 0xFFU : (uint8_t)clampf(s->t.r0_mOhm + 0.5f, 0.0f, 254.0f);
    const uint8_t  trip = ((s->fault_flags != 0U) || (s->t.system_state == BMS_STATE_FAULT_ISOLATED)) ? 1U : 0U;

    m->id = CAN_ID_TELEMETRY_PUB; m->dlc = 8;
    m->data[0] = (uint8_t)(cv >> 8); m->data[1] = (uint8_t)(cv & 0xFF);
    m->data[2] = (uint8_t)(ma >> 8); m->data[3] = (uint8_t)(ma & 0xFF);
    m->data[4] = soc; m->data[5] = soh; m->data[6] = r0;
    m->data[7] = (uint8_t)((s->t.active_battery_id & 0x0FU) | ((s->t.balancing_mask & 0x03U) << 4) | (trip << 7));
}

static void BMS_BuildDiagResponse(const BMS_Shared_t *s, const CAN_Message_t *req, CAN_Message_t *rsp)
{
    memset(rsp, 0, sizeof(*rsp));
    rsp->id = CAN_ID_DIAG_RESPONSE;
    if ((req->dlc >= 1U) && (req->data[0] == 0x22U)) {
        const uint16_t r0  = (s->t.r0_mOhm < 0.0f) ? 0xFFFFU : (uint16_t)clampf(s->t.r0_mOhm * 100.0f + 0.5f, 0.0f, 65534.0f);
        const int16_t  t10 = (int16_t)lroundf(clampf(s->t.cell_temp_C * 10.0f, -1000.0f, 2000.0f));
        rsp->dlc = 8;
        rsp->data[0] = 0x62;
        rsp->data[1] = (uint8_t)(r0 >> 8);  rsp->data[2] = (uint8_t)(r0 & 0xFF);
        rsp->data[3] = s->t.balancing_mask;
        rsp->data[4] = s->fault_flags;
        rsp->data[5] = (uint8_t)s->t.system_state;
        rsp->data[6] = (uint8_t)(((uint16_t)t10) >> 8); rsp->data[7] = (uint8_t)(((uint16_t)t10) & 0xFF);
    } else {
        rsp->dlc = 3;
        rsp->data[0] = 0x7F; rsp->data[1] = (req->dlc >= 1U) ? req->data[0] : 0x00; rsp->data[2] = 0x11;
    }
}

static HAL_StatusTypeDef BMS_SendFrame(const CAN_Message_t *m, uint8_t can_ready)
{
    HAL_StatusTypeDef st = HAL_OK;
    if (can_ready) { st = MCP2515_Transmit(&hspi2, m); }
    UART_MirrorFrame(m);
    return st;
}

void StartCanBroadcastTask(void const *argument)
{
    (void)argument;
    uint8_t  can_ready = 0;
    uint32_t wake, tick = 0, retry_ms = 0, tx_fail = 0;
    CAN_Message_t rx, tx;
    BMS_Shared_t s;

    can_ready = (MCP2515_Init(&hspi2) == HAL_OK) ? 1U : 0U;
    if (can_ready) { UART_Write("BMS: CAN module OK\r\n", 20U); }
    else           { UART_Write("BMS: CAN module NOT FOUND\r\n", 27U); }

    wake = osKernelSysTick();
    for (;;) {
        osDelayUntil(&wake, 10U);
        WDG_CheckIn(2);
        tick++;

        if (can_ready && ((g_can_int_flag != 0U) || (MCP2515_CheckInterrupt() != 0U))) {
            g_can_int_flag = 0;
            while (MCP2515_Receive(&hspi2, &rx)) {
                if ((rx.id == CAN_ID_DIAG_REQUEST) && (rx.dlc >= 1U)) {
                    BMS_Snapshot(&s);
                    BMS_BuildDiagResponse(&s, &rx, &tx);
                    (void)BMS_SendFrame(&tx, can_ready);
                }
            }
        }

        uint8_t diag_req = 0;
        while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) || __HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
            const uint8_t c = (uint8_t)(huart2.Instance->DR & 0xFFU);
            if ((c == 'D') || (c == 'd')) { diag_req = 1; }
#if BMS_WDG_TEST_HOOK
            if ((c == 'W') || (c == 'w')) {
                const char *wm = "BMS: WDG TEST - CAN task frozen on purpose\r\n";
                UART_Write(wm, (uint16_t)strlen(wm));
                for (;;) { }
            }
#endif
        }
        if (diag_req) {
            CAN_Message_t req = { CAN_ID_DIAG_REQUEST, 1, { 0x22 } };
            BMS_Snapshot(&s);
            BMS_BuildDiagResponse(&s, &req, &tx);
            (void)BMS_SendFrame(&tx, can_ready);
        }

        if ((tick % 10U) == 0U) {
            BMS_Snapshot(&s);
            BMS_BuildTelemetryFrame(&s, &tx);
            const HAL_StatusTypeDef st = BMS_SendFrame(&tx, can_ready);
            tx_fail = (can_ready && (st != HAL_OK)) ? (tx_fail + 1U) : 0U;
        }

        if (!can_ready || (tx_fail >= 3U)) {
            if ((osKernelSysTick() - retry_ms) >= 1000U) {
                retry_ms = osKernelSysTick();
                const uint8_t was_ready = can_ready;
                can_ready = (MCP2515_Init(&hspi2) == HAL_OK) ? 1U : 0U;
                if (can_ready && !was_ready) { UART_Write("BMS: CAN module OK\r\n", 20U); }
                tx_fail = 0;
            }
        }
#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
        g_stack_free[2] = (uint16_t)uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) { HAL_IncTick(); }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == CAN_INT_Pin) { g_can_int_flag = 1; }
}

#if BMS_OWN_EXTI1_ISR
void EXTI1_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(CAN_INT_Pin); }
#endif

void Error_Handler(void)
{
    __disable_irq();
    HAL_GPIO_WritePin(GPIOC, GATE_BATT1_Pin | GATE_BATT2_Pin | GATE_BATT3_Pin | PULSE_DIAG_Pin | BMS_MAIN_GATE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, BAL_BATT1_Pin | BAL_BATT2_Pin, GPIO_PIN_RESET);
    while (1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { (void)file; (void)line; }
#endif
