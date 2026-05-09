#include "laserControl.h"
#include <math.h>

DAC8563_HandleTypeDef hdac; 
float vPitch = 0.0f;
float vYaw = 0.0f;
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

typedef struct {
    float x;
    float y;
} BWPoint;

typedef struct {
    int16_t a;
    int16_t b;
    int16_t c;
} BWTriangle;

typedef struct {
    int16_t a;
    int16_t b;
} BWEdge;

#define CALIB_MAX_SAMPLES 64
#define CALIB_MAX_TRIANGLES 300
#define BW_MAX_POINTS (CALIB_MAX_SAMPLES + 3)
#define BW_MAX_TRI_WORK (CALIB_MAX_TRIANGLES + CALIB_MAX_SAMPLES)
#define BW_MAX_EDGE_WORK (BW_MAX_TRI_WORK * 3)
#define MLS_NEIGHBOR_COUNT 8
#define MLS_WEIGHT_EPS 1e-5f
#define CALIB_FLASH_MAGIC   0x43414C42u  /* 'CALB' */
#define CALIB_FLASH_VERSION 0x00020000u
#define CALIB_FLASH_ADDR    0x080E0000u  /* STM32F407 sector 11 */

static CalibSample g_calib_samples[CALIB_MAX_SAMPLES];
static TriIndex g_triangles[CALIB_MAX_TRIANGLES];
static uint8_t g_calib_sample_count = 0;
static uint16_t g_triangle_count = 0;
static uint8_t g_triangulation_valid = 0;
static uint8_t g_matrix_valid = 0;
static uint8_t g_calib_dirty = 0;
static float g_pitch_coeff[3] = {1.0f, 0.0f, 0.0f};
static float g_yaw_coeff[3] = {0.0f, 1.0f, 0.0f};
static BWPoint g_bw_points[BW_MAX_POINTS];
static BWTriangle g_bw_triangles[BW_MAX_TRI_WORK];
static uint8_t g_bw_tri_active[BW_MAX_TRI_WORK];
static BWEdge g_bw_polygon[BW_MAX_EDGE_WORK];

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

static CalibFlashBlob g_flash_blob;

struct calibPoint{
    float pitch,yaw;
    float vPitch,vYaw;
}pointA,pointB;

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
    CalibFlashBlob *blob = &g_flash_blob;
    blob->magic = CALIB_FLASH_MAGIC;
    blob->version = CALIB_FLASH_VERSION;
    blob->sample_count = g_calib_sample_count;
    blob->triangle_count = g_triangle_count;
    blob->triangulation_valid = g_triangulation_valid;
    blob->matrix_valid = g_matrix_valid;

    for (uint8_t i = 0; i < 3; i++) {
        blob->pitch_coeff[i] = g_pitch_coeff[i];
        blob->yaw_coeff[i] = g_yaw_coeff[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_SAMPLES; i++) {
        blob->samples[i] = g_calib_samples[i];
    }
    for (uint16_t i = 0; i < CALIB_MAX_TRIANGLES; i++) {
        blob->triangles[i] = g_triangles[i];
    }

    blob->crc32 = 0u;
    blob->crc32 = crc32_compute((const uint8_t *)blob, (uint32_t)(sizeof(CalibFlashBlob) - sizeof(uint32_t)));

    __disable_irq();
    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_error = 0;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    erase.Sector = FLASH_SECTOR_11;
    erase.NbSectors = 1;

    if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK) {
        HAL_FLASH_Lock();
        __enable_irq();
        return 0;
    }

    const uint32_t *src = (const uint32_t *)blob;
    uint32_t words = (uint32_t)(sizeof(CalibFlashBlob) / sizeof(uint32_t));
    uint32_t addr = CALIB_FLASH_ADDR;
    for (uint32_t i = 0; i < words; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            __enable_irq();
            return 0;
        }
        addr += 4u;
    }

    HAL_FLASH_Lock();
    __enable_irq();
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
    g_triangle_count = (uint16_t)blob->triangle_count;
    g_triangulation_valid = (uint8_t)(blob->triangulation_valid ? 1u : 0u);
    g_matrix_valid = (uint8_t)(blob->matrix_valid ? 1u : 0u);
    for (uint8_t i = 0; i < 3; i++) {
        g_pitch_coeff[i] = blob->pitch_coeff[i];
        g_yaw_coeff[i] = blob->yaw_coeff[i];
    }
    for (uint8_t i = 0; i < CALIB_MAX_SAMPLES; i++) {
        g_calib_samples[i] = blob->samples[i];
    }
    for (uint16_t i = 0; i < CALIB_MAX_TRIANGLES; i++) {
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

static float orient2d(const BWPoint *p0, const BWPoint *p1, const BWPoint *p2)
{
    return (p1->x - p0->x) * (p2->y - p0->y) - (p1->y - p0->y) * (p2->x - p0->x);
}

static uint8_t pointInCircumcircle(const BWPoint *pts, int16_t ia, int16_t ib, int16_t ic, int16_t ip)
{
    const BWPoint *a = &pts[ia];
    const BWPoint *b = &pts[ib];
    const BWPoint *c = &pts[ic];
    const BWPoint *p = &pts[ip];

    float ax = a->x - p->x;
    float ay = a->y - p->y;
    float bx = b->x - p->x;
    float by = b->y - p->y;
    float cx = c->x - p->x;
    float cy = c->y - p->y;

    float det = (ax * ax + ay * ay) * (bx * cy - by * cx)
              - (bx * bx + by * by) * (ax * cy - ay * cx)
              + (cx * cx + cy * cy) * (ax * by - ay * bx);

    float ori = orient2d(a, b, c);
    if (ori > 0.0f) {
        return (det > 1e-6f) ? 1u : 0u;
    }
    return (det < -1e-6f) ? 1u : 0u;
}

static void polygonAddOrCancelEdge(BWEdge *polygon, uint16_t *polyCount, int16_t a, int16_t b)
{
    for (uint16_t i = 0; i < *polyCount; i++) {
        if (polygon[i].a == b && polygon[i].b == a) {
            polygon[i] = polygon[*polyCount - 1u];
            (*polyCount)--;
            return;
        }
    }

    if (*polyCount < BW_MAX_EDGE_WORK) {
        polygon[*polyCount].a = a;
        polygon[*polyCount].b = b;
        (*polyCount)++;
    }
}

static uint16_t compactActiveTriangles(BWTriangle *tris, uint8_t *active, uint16_t count)
{
    uint16_t out = 0;
    for (uint16_t i = 0; i < count; i++) {
        if (active[i]) {
            tris[out] = tris[i];
            active[out] = 1;
            out++;
        }
    }
    return out;
}

static void rebuildTriangulation(void)
{
    g_triangle_count = 0;
    g_triangulation_valid = 0;

    if (g_calib_sample_count < 3) {
        return;
    }

    float minx = g_calib_samples[0].pitch;
    float maxx = g_calib_samples[0].pitch;
    float miny = g_calib_samples[0].yaw;
    float maxy = g_calib_samples[0].yaw;

    for (uint8_t i = 0; i < g_calib_sample_count; i++) {
        if (g_calib_samples[i].pitch < minx) minx = g_calib_samples[i].pitch;
        if (g_calib_samples[i].pitch > maxx) maxx = g_calib_samples[i].pitch;
        if (g_calib_samples[i].yaw < miny) miny = g_calib_samples[i].yaw;
        if (g_calib_samples[i].yaw > maxy) maxy = g_calib_samples[i].yaw;

        g_bw_points[(uint16_t)(i + 3u)].x = g_calib_samples[i].pitch;
        g_bw_points[(uint16_t)(i + 3u)].y = g_calib_samples[i].yaw;
    }

    float dx = maxx - minx;
    float dy = maxy - miny;
    float dmax = (dx > dy) ? dx : dy;
    if (dmax < 1.0f) {
        dmax = 1.0f;
    }
    float midx = 0.5f * (minx + maxx);
    float midy = 0.5f * (miny + maxy);

    g_bw_points[0].x = midx - 20.0f * dmax;
    g_bw_points[0].y = midy - dmax;
    g_bw_points[1].x = midx;
    g_bw_points[1].y = midy + 20.0f * dmax;
    g_bw_points[2].x = midx + 20.0f * dmax;
    g_bw_points[2].y = midy - dmax;

    uint16_t triCount = 1;
    g_bw_triangles[0].a = 0;
    g_bw_triangles[0].b = 1;
    g_bw_triangles[0].c = 2;
    g_bw_tri_active[0] = 1;

    for (uint16_t p = 3; p < (uint16_t)(g_calib_sample_count + 3u); p++) {
        uint16_t polyCount = 0;

        for (uint16_t t = 0; t < triCount; t++) {
            if (!g_bw_tri_active[t]) {
                continue;
            }

            if (pointInCircumcircle(g_bw_points,
                                    g_bw_triangles[t].a,
                                    g_bw_triangles[t].b,
                                    g_bw_triangles[t].c,
                                    (int16_t)p)) {
                g_bw_tri_active[t] = 0;

                polygonAddOrCancelEdge(g_bw_polygon, &polyCount, g_bw_triangles[t].a, g_bw_triangles[t].b);
                polygonAddOrCancelEdge(g_bw_polygon, &polyCount, g_bw_triangles[t].b, g_bw_triangles[t].c);
                polygonAddOrCancelEdge(g_bw_polygon, &polyCount, g_bw_triangles[t].c, g_bw_triangles[t].a);
            }
        }

        triCount = compactActiveTriangles(g_bw_triangles, g_bw_tri_active, triCount);

        for (uint16_t e = 0; e < polyCount; e++) {
            if (triCount >= BW_MAX_TRI_WORK) {
                break;
            }

            int16_t a = g_bw_polygon[e].a;
            int16_t b = g_bw_polygon[e].b;
            if (orient2d(&g_bw_points[a], &g_bw_points[b], &g_bw_points[p]) < 0.0f) {
                int16_t tmp = a;
                a = b;
                b = tmp;
            }

            g_bw_triangles[triCount].a = a;
            g_bw_triangles[triCount].b = b;
            g_bw_triangles[triCount].c = (int16_t)p;
            g_bw_tri_active[triCount] = 1;
            triCount++;
        }
    }

    triCount = compactActiveTriangles(g_bw_triangles, g_bw_tri_active, triCount);

    for (uint16_t t = 0; t < triCount; t++) {
        int16_t a = g_bw_triangles[t].a;
        int16_t b = g_bw_triangles[t].b;
        int16_t c = g_bw_triangles[t].c;
        if (a < 3 || b < 3 || c < 3) {
            continue;
        }

        if (g_triangle_count >= CALIB_MAX_TRIANGLES) {
            break;
        }

        g_triangles[g_triangle_count].i0 = (uint8_t)(a - 3);
        g_triangles[g_triangle_count].i1 = (uint8_t)(b - 3);
        g_triangles[g_triangle_count].i2 = (uint8_t)(c - 3);
        g_triangles[g_triangle_count].reserve = 0;
        g_triangle_count++;
    }

    g_triangulation_valid = (g_triangle_count > 0u) ? 1u : 0u;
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

    for (uint16_t t = 0; t < g_triangle_count; t++) {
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

static uint8_t interpolateByMLS(float pitch, float yaw, float *outPitch, float *outYaw)
{
    if (g_calib_sample_count == 0u) {
        return 0;
    }

    if (g_calib_sample_count == 1u) {
        *outPitch = g_calib_samples[0].vPitch;
        *outYaw = g_calib_samples[0].vYaw;
        return 1;
    }

    uint8_t k = g_calib_sample_count;
    if (k > MLS_NEIGHBOR_COUNT) {
        k = MLS_NEIGHBOR_COUNT;
    }

    uint8_t nearest_idx[MLS_NEIGHBOR_COUNT];
    float nearest_d2[MLS_NEIGHBOR_COUNT];
    for (uint8_t i = 0; i < k; i++) {
        nearest_idx[i] = 0u;
        nearest_d2[i] = 1e30f;
    }

    for (uint8_t i = 0; i < g_calib_sample_count; i++) {
        float dx = pitch - g_calib_samples[i].pitch;
        float dy = yaw - g_calib_samples[i].yaw;
        float d2 = dx * dx + dy * dy;

        if (d2 < nearest_d2[k - 1u]) {
            uint8_t pos = (uint8_t)(k - 1u);
            while (pos > 0u && d2 < nearest_d2[(uint8_t)(pos - 1u)]) {
                nearest_d2[pos] = nearest_d2[(uint8_t)(pos - 1u)];
                nearest_idx[pos] = nearest_idx[(uint8_t)(pos - 1u)];
                pos--;
            }
            nearest_d2[pos] = d2;
            nearest_idx[pos] = i;
        }
    }

    float ata[3][3] = {{0.0f}};
    float atb_pitch[3] = {0.0f, 0.0f, 0.0f};
    float atb_yaw[3] = {0.0f, 0.0f, 0.0f};

    for (uint8_t n = 0; n < k; n++) {
        const CalibSample *s = &g_calib_samples[nearest_idx[n]];
        float x[3] = {s->pitch, s->yaw, 1.0f};
        float w = 1.0f / (nearest_d2[n] + MLS_WEIGHT_EPS);

        for (uint8_t r = 0; r < 3; r++) {
            for (uint8_t c = 0; c < 3; c++) {
                ata[r][c] += w * x[r] * x[c];
            }
            atb_pitch[r] += w * x[r] * s->vPitch;
            atb_yaw[r] += w * x[r] * s->vYaw;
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
    if (solve3x3(ata_for_pitch, atb_pitch, pitch_coeff) &&
        solve3x3(ata_for_yaw, atb_yaw, yaw_coeff)) {
        *outPitch = pitch_coeff[0] * pitch + pitch_coeff[1] * yaw + pitch_coeff[2];
        *outYaw = yaw_coeff[0] * pitch + yaw_coeff[1] * yaw + yaw_coeff[2];
        return 1;
    }

    /* Fallback to inverse-distance weighted average if local fit is ill-conditioned. */
    float w_sum = 0.0f;
    float vp_sum = 0.0f;
    float vy_sum = 0.0f;
    for (uint8_t n = 0; n < k; n++) {
        const CalibSample *s = &g_calib_samples[nearest_idx[n]];
        float w = 1.0f / (nearest_d2[n] + MLS_WEIGHT_EPS);
        w_sum += w;
        vp_sum += w * s->vPitch;
        vy_sum += w * s->vYaw;
    }

    if (w_sum <= 0.0f) {
        return 0;
    }

    *outPitch = vp_sum / w_sum;
    *outYaw = vy_sum / w_sum;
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
        //vPitch += rc_ctrl.rc.ch[3] * 0.0001f;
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

    if (g_calib_sample_count >= 3 && interpolateByMLS(pitch, yaw, &outPitch, &outYaw)) {
        vPitch = outPitch;
        vYaw = outYaw;
    } else if (interpolateByTriangulation(pitch, yaw, &outPitch, &outYaw)) {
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