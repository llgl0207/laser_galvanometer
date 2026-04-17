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

typedef struct {
    uint8_t i0;
    uint8_t i1;
    uint8_t i2;
    uint8_t reserve;
} TriIndex;

#define CALIB_MAX_SAMPLES 16
#define CALIB_MAX_TRIANGLES 48
#define CALIB_FLASH_MAGIC   0x43414C42u  /* 'CALB' */
#define CALIB_FLASH_VERSION 0x00020000u
#define CALIB_FLASH_ADDR    0x080E0000u  /* STM32F407 sector 11 */

static CalibSample g_calib_samples[CALIB_MAX_SAMPLES];
static TriIndex g_triangles[CALIB_MAX_TRIANGLES];
static uint8_t g_calib_sample_count = 0;
static uint8_t g_triangle_count = 0;
static uint8_t g_triangulation_valid = 0;
static uint8_t g_matrix_valid = 0;
static uint8_t g_calib_dirty = 0;
static float g_pitch_coeff[3] = {1.0f, 0.0f, 0.0f};
static float g_yaw_coeff[3] = {0.0f, 1.0f, 0.0f};

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_count;
    uint32_t triangle_count;
    uint32_t triangulation_valid;
    uint32_t matrix_valid;
    float pitch_coeff[3];
    float yaw_coeff[3];
    CalibSample samples[CALIB_MAX_SAMPLES];
    TriIndex triangles[CALIB_MAX_TRIANGLES];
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
    blob.triangle_count = g_triangle_count;
    blob.triangulation_valid = g_triangulation_valid;
    blob.matrix_valid = g_matrix_valid;

    for (uint8_t i = 0; i < 3; i++) {
        blob.pitch_coeff[i] = g_pitch_coeff[i];
        blob.yaw_coeff[i] = g_yaw_coeff[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_SAMPLES; i++) {
        blob.samples[i] = g_calib_samples[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_TRIANGLES; i++) {
        blob.triangles[i] = g_triangles[i];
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
    if (blob->triangle_count > CALIB_MAX_TRIANGLES) {
        return 0;
    }

    uint32_t expected_crc = crc32_compute((const uint8_t *)blob, (uint32_t)(sizeof(CalibFlashBlob) - sizeof(uint32_t)));
    if (expected_crc != blob->crc32) {
        return 0;
    }

    g_calib_sample_count = (uint8_t)blob->sample_count;
    g_triangle_count = (uint8_t)blob->triangle_count;
    g_triangulation_valid = (uint8_t)(blob->triangulation_valid ? 1u : 0u);
    g_matrix_valid = (uint8_t)(blob->matrix_valid ? 1u : 0u);
    for (uint8_t i = 0; i < 3; i++) {
        g_pitch_coeff[i] = blob->pitch_coeff[i];
        g_yaw_coeff[i] = blob->yaw_coeff[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_SAMPLES; i++) {
        g_calib_samples[i] = blob->samples[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_TRIANGLES; i++) {
        g_triangles[i] = blob->triangles[i];
    }

    g_calib_dirty = 0;
    return 1;
}

static uint8_t solveBarycentric(uint8_t i0, uint8_t i1, uint8_t i2, float x, float y, float *l0, float *l1, float *l2)
{
    const CalibSample *p0 = &g_calib_samples[i0];
    const CalibSample *p1 = &g_calib_samples[i1];
    const CalibSample *p2 = &g_calib_samples[i2];

    float den = (p1->yaw - p2->yaw) * (p0->pitch - p2->pitch) +
                (p2->pitch - p1->pitch) * (p0->yaw - p2->yaw);
    if (fabsf(den) < 1e-6f) {
        return 0;
    }

    *l0 = ((p1->yaw - p2->yaw) * (x - p2->pitch) + (p2->pitch - p1->pitch) * (y - p2->yaw)) / den;
    *l1 = ((p2->yaw - p0->yaw) * (x - p2->pitch) + (p0->pitch - p2->pitch) * (y - p2->yaw)) / den;
    *l2 = 1.0f - *l0 - *l1;
    return 1;
}

static void rebuildTriangulation(void)
{
    g_triangle_count = 0;
    g_triangulation_valid = 0;

    if (g_calib_sample_count < 3) {
        return;
    }

    for (uint8_t i = 0; i < g_calib_sample_count; i++) {
        for (uint8_t j = (uint8_t)(i + 1); j < g_calib_sample_count; j++) {
            for (uint8_t k = (uint8_t)(j + 1); k < g_calib_sample_count; k++) {
                float ax = g_calib_samples[i].pitch;
                float ay = g_calib_samples[i].yaw;
                float bx = g_calib_samples[j].pitch;
                float by = g_calib_samples[j].yaw;
                float cx = g_calib_samples[k].pitch;
                float cy = g_calib_samples[k].yaw;

                float area2 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
                if (fabsf(area2) < 1e-6f) {
                    continue;
                }

                float d = 2.0f * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
                if (fabsf(d) < 1e-6f) {
                    continue;
                }

                float a2 = ax * ax + ay * ay;
                float b2 = bx * bx + by * by;
                float c2 = cx * cx + cy * cy;
                float ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
                float uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
                float r2 = (ux - ax) * (ux - ax) + (uy - ay) * (uy - ay);

                uint8_t valid = 1;
                for (uint8_t m = 0; m < g_calib_sample_count; m++) {
                    if (m == i || m == j || m == k) {
                        continue;
                    }
                    float dx = g_calib_samples[m].pitch - ux;
                    float dy = g_calib_samples[m].yaw - uy;
                    float dist2 = dx * dx + dy * dy;
                    if (dist2 < (r2 - 1e-5f)) {
                        valid = 0;
                        break;
                    }
                }

                if (valid) {
                    if (g_triangle_count >= CALIB_MAX_TRIANGLES) {
                        g_triangulation_valid = (g_triangle_count > 0) ? 1 : 0;
                        g_calib_dirty = 1;
                        return;
                    }
                    g_triangles[g_triangle_count].i0 = i;
                    g_triangles[g_triangle_count].i1 = j;
                    g_triangles[g_triangle_count].i2 = k;
                    g_triangles[g_triangle_count].reserve = 0;
                    g_triangle_count++;
                }
            }
        }
    }

    g_triangulation_valid = (g_triangle_count > 0) ? 1 : 0;
    g_calib_dirty = 1;
}

static uint8_t interpolateByTriangulation(float pitch, float yaw, float *outPitch, float *outYaw)
{
    if (!g_triangulation_valid || g_triangle_count == 0) {
        return 0;
    }

    int16_t best_idx = -1;
    float best_area = 0.0f;
    float best_l0 = 0.0f, best_l1 = 0.0f, best_l2 = 0.0f;

    for (uint8_t t = 0; t < g_triangle_count; t++) {
        float l0, l1, l2;
        if (!solveBarycentric(g_triangles[t].i0, g_triangles[t].i1, g_triangles[t].i2, pitch, yaw, &l0, &l1, &l2)) {
            continue;
        }

        if (l0 >= -1e-3f && l1 >= -1e-3f && l2 >= -1e-3f) {
            const CalibSample *p0 = &g_calib_samples[g_triangles[t].i0];
            const CalibSample *p1 = &g_calib_samples[g_triangles[t].i1];
            const CalibSample *p2 = &g_calib_samples[g_triangles[t].i2];
            float area = fabsf((p1->pitch - p0->pitch) * (p2->yaw - p0->yaw) -
                               (p1->yaw - p0->yaw) * (p2->pitch - p0->pitch));

            if (best_idx < 0 || area < best_area) {
                best_idx = (int16_t)t;
                best_area = area;
                best_l0 = l0;
                best_l1 = l1;
                best_l2 = l2;
            }
        }
    }

    if (best_idx >= 0) {
        const TriIndex *tri = &g_triangles[(uint8_t)best_idx];
        const CalibSample *p0 = &g_calib_samples[tri->i0];
        const CalibSample *p1 = &g_calib_samples[tri->i1];
        const CalibSample *p2 = &g_calib_samples[tri->i2];

        *outPitch = best_l0 * p0->vPitch + best_l1 * p1->vPitch + best_l2 * p2->vPitch;
        *outYaw = best_l0 * p0->vYaw + best_l1 * p1->vYaw + best_l2 * p2->vYaw;
        return 1;
    }

    return 0;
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

    g_calib_dirty = 1;
}

static void resetCalibSamples(void)
{
    g_calib_sample_count = 0;
    g_triangle_count = 0;
    g_triangulation_valid = 0;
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
    if (!g_triangulation_valid && g_calib_sample_count >= 3) {
        rebuildTriangulation();
    }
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
            rebuildTriangulation();
        }
        laserSetAngle(Pitch_cmd, Yaw_cmd);
    }

    if (lastS1 == 2 && rc_ctrl.rc.s[1] == 3 && g_calib_dirty &&
        (g_triangulation_valid || g_matrix_valid || g_calib_sample_count > 0)) {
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
    float outPitch = 0.0f;
    float outYaw = 0.0f;

    if (interpolateByTriangulation(pitch, yaw, &outPitch, &outYaw)) {
        vPitch = outPitch;
        vYaw = outYaw;
    } else if (g_matrix_valid) {
        vPitch = g_pitch_coeff[0] * pitch + g_pitch_coeff[1] * yaw + g_pitch_coeff[2];
        vYaw = g_yaw_coeff[0] * pitch + g_yaw_coeff[1] * yaw + g_yaw_coeff[2];
    } else if (g_calib_sample_count > 0) {
        uint8_t best = 0;
        float best_d2 = 1e30f;
        for (uint8_t i = 0; i < g_calib_sample_count; i++) {
            float dx = pitch - g_calib_samples[i].pitch;
            float dy = yaw - g_calib_samples[i].yaw;
            float d2 = dx * dx + dy * dy;
            if (d2 < best_d2) {
                best_d2 = d2;
                best = i;
            }
        }
        vPitch = g_calib_samples[best].vPitch;
        vYaw = g_calib_samples[best].vYaw;
    } else {
        vPitch = v0k * pitch + v0b;
        vYaw = v1k * yaw + v1b;
    }
}