#include "laserControl.h"
#include <math.h>

DAC8563_HandleTypeDef hdac; 
float vPitch = 0.0f;
float vYaw = 0.0f;
float Pitch_cmd = 0,Yaw_cmd = 0;
float v0k=1,v0b=0;
float v1k=1,v1b=0;

typedef struct {
    float pitch;
    float yaw;
    float vPitch;
    float vYaw;
} CalibSample;

#define CALIB_MAX_SAMPLES 16
#define CALIB_FLASH_MAGIC   0x43414C42u  /* 'CALB' */
#define CALIB_FLASH_VERSION 0x00010001u
#define CALIB_FLASH_ADDR    0x080E0000u  /* STM32F407 sector 11 */

static CalibSample g_calib_samples[CALIB_MAX_SAMPLES];
static uint8_t g_calib_sample_count = 0;
static uint8_t g_matrix_valid = 0;
static uint8_t g_calib_dirty = 0;
static float g_pitch_coeff[3] = {1.0f, 0.0f, 0.0f};
static float g_yaw_coeff[3] = {0.0f, 1.0f, 0.0f};

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_count;
    uint32_t matrix_valid;
    float pitch_coeff[3];
    float yaw_coeff[3];
    CalibSample samples[CALIB_MAX_SAMPLES];
    uint32_t crc32;
} CalibFlashBlob;

struct calibPoint{
    float pitch,yaw;
    float vPitch,vYaw;
}pointA,pointB;
uint8_t fireAdvise = 0;

static uint32_t crc32_compute(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static uint8_t saveCalibrationToFlash(void)
{
    CalibFlashBlob blob;
    blob.magic = CALIB_FLASH_MAGIC;
    blob.version = CALIB_FLASH_VERSION;
    blob.sample_count = g_calib_sample_count;
    blob.matrix_valid = g_matrix_valid;

    for (uint8_t i = 0; i < 3; i++) {
        blob.pitch_coeff[i] = g_pitch_coeff[i];
        blob.yaw_coeff[i] = g_yaw_coeff[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_SAMPLES; i++) {
        blob.samples[i] = g_calib_samples[i];
    }

    blob.crc32 = 0u;
    blob.crc32 = crc32_compute((const uint8_t *)&blob, (uint32_t)(sizeof(CalibFlashBlob) - sizeof(uint32_t)));

    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_error = 0;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    erase.Sector = FLASH_SECTOR_11;
    erase.NbSectors = 1;

    if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return 0;
    }

    const uint32_t *src = (const uint32_t *)&blob;
    uint32_t words = (uint32_t)(sizeof(CalibFlashBlob) / sizeof(uint32_t));
    uint32_t addr = CALIB_FLASH_ADDR;
    for (uint32_t i = 0; i < words; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return 0;
        }
        addr += 4u;
    }

    HAL_FLASH_Lock();
    return 1;
}

static uint8_t loadCalibrationFromFlash(void)
{
    const CalibFlashBlob *blob = (const CalibFlashBlob *)CALIB_FLASH_ADDR;

    if (blob->magic != CALIB_FLASH_MAGIC || blob->version != CALIB_FLASH_VERSION) {
        return 0;
    }
    if (blob->sample_count > CALIB_MAX_SAMPLES) {
        return 0;
    }

    uint32_t expected_crc = crc32_compute((const uint8_t *)blob, (uint32_t)(sizeof(CalibFlashBlob) - sizeof(uint32_t)));
    if (expected_crc != blob->crc32) {
        return 0;
    }

    g_calib_sample_count = (uint8_t)blob->sample_count;
    g_matrix_valid = (uint8_t)(blob->matrix_valid ? 1u : 0u);
    for (uint8_t i = 0; i < 3; i++) {
        g_pitch_coeff[i] = blob->pitch_coeff[i];
        g_yaw_coeff[i] = blob->yaw_coeff[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_SAMPLES; i++) {
        g_calib_samples[i] = blob->samples[i];
    }

    g_calib_dirty = 0;
    return 1;
}

static uint8_t solve3x3(float a[3][3], float b[3], float out[3])
{
    float aug[3][4];
    for (uint8_t i = 0; i < 3; i++) {
        for (uint8_t j = 0; j < 3; j++) {
            aug[i][j] = a[i][j];
        }
        aug[i][3] = b[i];
    }

    for (uint8_t col = 0; col < 3; col++) {
        uint8_t pivot = col;
        float maxv = fabsf(aug[col][col]);
        for (uint8_t r = (uint8_t)(col + 1); r < 3; r++) {
            float v = fabsf(aug[r][col]);
            if (v > maxv) {
                maxv = v;
                pivot = r;
            }
        }
        if (maxv < 1e-6f) {
            return 0;
        }
        if (pivot != col) {
            for (uint8_t c = col; c < 4; c++) {
                float tmp = aug[col][c];
                aug[col][c] = aug[pivot][c];
                aug[pivot][c] = tmp;
            }
        }

        float diag = aug[col][col];
        for (uint8_t c = col; c < 4; c++) {
            aug[col][c] /= diag;
        }

        for (uint8_t r = 0; r < 3; r++) {
            if (r == col) {
                continue;
            }
            float factor = aug[r][col];
            for (uint8_t c = col; c < 4; c++) {
                aug[r][c] -= factor * aug[col][c];
            }
        }
    }

    out[0] = aug[0][3];
    out[1] = aug[1][3];
    out[2] = aug[2][3];
    return 1;
}

static void updateMatrixFromSamples(void)
{
    if (g_calib_sample_count < 3) {
        g_matrix_valid = 0;
        return;
    }

    float ata[3][3] = {{0.0f}};
    float atb_pitch[3] = {0.0f, 0.0f, 0.0f};
    float atb_yaw[3] = {0.0f, 0.0f, 0.0f};

    for (uint8_t i = 0; i < g_calib_sample_count; i++) {
        float x[3] = {
            g_calib_samples[i].pitch,
            g_calib_samples[i].yaw,
            1.0f
        };

        for (uint8_t r = 0; r < 3; r++) {
            for (uint8_t c = 0; c < 3; c++) {
                ata[r][c] += x[r] * x[c];
            }
        }

        for (uint8_t r = 0; r < 3; r++) {
            atb_pitch[r] += x[r] * g_calib_samples[i].vPitch;
            atb_yaw[r] += x[r] * g_calib_samples[i].vYaw;
        }
    }

    float ata_for_pitch[3][3];
    float ata_for_yaw[3][3];
    for (uint8_t r = 0; r < 3; r++) {
        for (uint8_t c = 0; c < 3; c++) {
            ata_for_pitch[r][c] = ata[r][c];
            ata_for_yaw[r][c] = ata[r][c];
        }
    }

    float pitch_coeff[3];
    float yaw_coeff[3];
    if (!solve3x3(ata_for_pitch, atb_pitch, pitch_coeff)) {
        g_matrix_valid = 0;
        return;
    }
    if (!solve3x3(ata_for_yaw, atb_yaw, yaw_coeff)) {
        g_matrix_valid = 0;
        return;
    }

    for (uint8_t i = 0; i < 3; i++) {
        g_pitch_coeff[i] = pitch_coeff[i];
        g_yaw_coeff[i] = yaw_coeff[i];
    }
    g_matrix_valid = 1;
    g_calib_dirty = 1;
}

static void addCalibSample(float pitch, float yaw, float outPitch, float outYaw)
{
    if (g_calib_sample_count < CALIB_MAX_SAMPLES) {
        g_calib_samples[g_calib_sample_count].pitch = pitch;
        g_calib_samples[g_calib_sample_count].yaw = yaw;
        g_calib_samples[g_calib_sample_count].vPitch = outPitch;
        g_calib_samples[g_calib_sample_count].vYaw = outYaw;
        g_calib_sample_count++;
    } else {
        for (uint8_t i = 1; i < CALIB_MAX_SAMPLES; i++) {
            g_calib_samples[i - 1] = g_calib_samples[i];
        }
        g_calib_samples[CALIB_MAX_SAMPLES - 1].pitch = pitch;
        g_calib_samples[CALIB_MAX_SAMPLES - 1].yaw = yaw;
        g_calib_samples[CALIB_MAX_SAMPLES - 1].vPitch = outPitch;
        g_calib_samples[CALIB_MAX_SAMPLES - 1].vYaw = outYaw;
    }
}

static void resetCalibSamples(void)
{
    g_calib_sample_count = 0;
    g_matrix_valid = 0;
    g_calib_dirty = 1;
}

void calibKB(void)
{//根据AB两点记录的参数做线性插值
    float dp = pointB.pitch - pointA.pitch;
    float dy = pointB.yaw - pointA.yaw;

    if (fabsf(dp) > 1e-6f) {
        v0k = (pointB.vPitch - pointA.vPitch) / dp;
        v0b = pointA.vPitch - v0k * pointA.pitch;
    }

    if (fabsf(dy) > 1e-6f) {
        v1k = (pointB.vYaw - pointA.vYaw) / dy;
        v1b = pointA.vYaw - v1k * pointA.yaw;
    }
}
void laserInit(void)
{
    if (DAC8563_Init(&hdac,
                     &hspi2,
                     CS_GPIO_Port,
                     CS_Pin,
                     LDAC_GPIO_Port,
                     LDAC_Pin,
                     CLR_GPIO_Port,
                     CLR_Pin) != HAL_OK) {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
    } else {
        (void)DAC8563_SetVoltageBoth(&hdac, 0.0f, 0.0f);
    }

    (void)loadCalibrationFromFlash();
}
void laserUpdate(void)
{
    static uint8_t lastMode = 0;
    static uint8_t lastS1 = 0;
    uint8_t isManualCalib = (rc_ctrl.rc.s[0]==1 || rc_ctrl.rc.s[0]==2) && (rc_ctrl.rc.s[1]==1 || rc_ctrl.rc.s[1]==2);

    if(isManualCalib){
        if(lastMode == 3){
            vYaw = 0.0f;
            vPitch = 0.0f;
        }
        vPitch += rc_ctrl.rc.ch[3] * 0.0001f;
        vYaw += rc_ctrl.rc.ch[2] * 0.0001f;
        vPitch += rc_ctrl.rc.ch[1] * 0.00001f;
        vYaw += rc_ctrl.rc.ch[0] * 0.00001f;
        if(vPitch > 10.0f)vPitch = 10.0f;
        if(vYaw > 10.0f)vYaw = 10.0f;
        if(vPitch < -10.0f)vPitch = -10.0f;
        if(vYaw < -10.0f)vYaw = -10.0f;

    }else if(rc_ctrl.rc.s[0]==3||rc_ctrl.rc.s[1]!=1){
        if(lastS1 == 1 && lastMode == 1){
            pointA.pitch = Pitch_cmd;
            pointA.yaw = Yaw_cmd;
            pointA.vPitch = vPitch;
            pointA.vYaw = vYaw;
        }else if(lastS1 == 1 && lastMode == 2){
            pointB.pitch = Pitch_cmd;
            pointB.yaw = Yaw_cmd;
            pointB.vPitch = vPitch;
            pointB.vYaw = vYaw;
            calibKB();

            resetCalibSamples();
            addCalibSample(pointA.pitch, pointA.yaw, pointA.vPitch, pointA.vYaw);
            addCalibSample(pointB.pitch, pointB.yaw, pointB.vPitch, pointB.vYaw);
        }else if(lastS1 == 2 && (lastMode == 1 || lastMode == 2)){
            addCalibSample(Pitch_cmd, Yaw_cmd, vPitch, vYaw);
            updateMatrixFromSamples();
        }
        laserSetAngle(Pitch_cmd, Yaw_cmd);
    }

    if (lastS1 == 2 && rc_ctrl.rc.s[1] == 3 && g_matrix_valid && g_calib_dirty) {
        if (saveCalibrationToFlash()) {
            g_calib_dirty = 0;
            HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
        }
    }

    lastMode = rc_ctrl.rc.s[0];
    if(rc_ctrl.rc.s[1]==3)lastMode = 3;
    lastS1 = rc_ctrl.rc.s[1];
    DACoutput();
}

void DACoutput(void)
{
#if ATTACH_PITCH_TO == 0
    #if INVERT_PITCH == 0 && INVERT_YAW == 0
        (void)DAC8563_SetVoltageBothDMA(&hdac, vPitch, vYaw);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 0
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vPitch, vYaw);
    #elif INVERT_PITCH == 0 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, vPitch, -vYaw);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vPitch, -vYaw);
    #endif
#elif ATTACH_PITCH_TO == 1
    #if INVERT_PITCH == 0 && INVERT_YAW == 0
        (void)DAC8563_SetVoltageBothDMA(&hdac, vYaw, vPitch);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 0
    (void)DAC8563_SetVoltageBothDMA(&hdac, vYaw, -vPitch);
    #elif INVERT_PITCH == 0 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vYaw, vPitch);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vYaw, -vPitch);
    #endif
#endif
}

void laserSetAngle(float pitch, float yaw){
    if (g_matrix_valid) {
        vPitch = g_pitch_coeff[0] * pitch + g_pitch_coeff[1] * yaw + g_pitch_coeff[2];
        vYaw = g_yaw_coeff[0] * pitch + g_yaw_coeff[1] * yaw + g_yaw_coeff[2];
    } else {
        vPitch = v0k * pitch + v0b;
        vYaw = v1k * yaw + v1b;
    }
}