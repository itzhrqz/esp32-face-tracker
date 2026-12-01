
// ESP32-CAM face-tracking monitor mount
// 2x MG90S 360-degree (CONTINUOUS ROTATION) servos: yaw + pitch
//
// YAW:   GPIO 14 - generic STOP_US +/- SPEED_US control
// PITCH: GPIO 13 - experimentally calibrated pulse values
//
// PITCH calibration:
//   1400 us = UP
//   1500 us = STOP
//   1600 us = DOWN
//
// IMPORTANT:
// Assumes the physical test confirmed 1400 us moves UP and 1600 us moves DOWN.
//
// No face -> both servos stay stopped.
// Face detected -> move in timed bursts, then stop and measure again.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <list>
#include <vector>

#include "driver/ledc.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "human_face_detect_msr01.hpp"
#include "human_face_detect_mnp01.hpp"

static const char *TAG = "face_tracker";

// ---------------------------------------------------------------- camera pins

#define CAM_PIN_PWDN   32
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK    0
#define CAM_PIN_SIOD   26
#define CAM_PIN_SIOC   27
#define CAM_PIN_D7     35
#define CAM_PIN_D6     34
#define CAM_PIN_D5     39
#define CAM_PIN_D4     36
#define CAM_PIN_D3     21
#define CAM_PIN_D2     19
#define CAM_PIN_D1     18
#define CAM_PIN_D0      5
#define CAM_PIN_VSYNC  25
#define CAM_PIN_HREF   23
#define CAM_PIN_PCLK   22

// =============================================================== servo settings

#define SERVO_YAW_GPIO    14
#define SERVO_PITCH_GPIO  13

// Camera XCLK already owns TIMER_0 / CHANNEL_0.
#define SERVO_LEDC_MODE   LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER  LEDC_TIMER_1
#define SERVO_YAW_CH      LEDC_CHANNEL_2
#define SERVO_PITCH_CH    LEDC_CHANNEL_3

static constexpr uint32_t SERVO_FREQ_HZ    = 50;
static constexpr uint32_t SERVO_PERIOD_US  = 20000;
static constexpr uint32_t SERVO_DUTY_STEPS = 1u << 14;
static constexpr int SERVO_UPDATE_MS = 20;

// --------------------------------------------------------------- YAW settings

static constexpr float STOP_US = 1500.f;
static constexpr float SPEED_US = 100.f;

// ------------------------------------------------------------- PITCH settings
// Experimentally tested values from your standalone servo test.

static constexpr float PITCH_STOP_US = 1500.f;
static constexpr float PITCH_UP_US   = 1400.f;
static constexpr float PITCH_DOWN_US = 1600.f;

// Set true to remove PWM pulses when idle.
static constexpr bool STOP_BY_NO_PULSE = false;

// Approximate rotational speeds. Calibrate with the actual mechanical load.
static constexpr float YAW_DPS   = 150.f;
static constexpr float PITCH_DPS = 150.f;

// YAW direction:
// +1 = pulse above STOP_US turns RIGHT
// -1 = pulse above STOP_US turns LEFT
static constexpr float YAW_DIR = +1.f;

// Soft limits (estimated from movement time).
static constexpr float YAW_LIMIT_DEG   = 120.f;
static constexpr float PITCH_LIMIT_DEG = 30.f;

// Servo startup allowance.
static constexpr int START_LAG_MS = 40;

// Adaptive speed estimation.
static constexpr bool ADAPT_SPEED = true;
static constexpr float ADAPT_RATE = 0.5f;
static constexpr float DPS_MIN = 15.f;
static constexpr float DPS_MAX = 1500.f;

static constexpr bool RUN_SERVO_TEST_AT_BOOT = false;

// ================================================================ camera optics

static constexpr float CAM_HFOV_DEG = 54.f;
static constexpr float CAM_VFOV_DEG = 41.f;

// ================================================================ control tuning

static constexpr float KP = 1.2f;
static constexpr float DEADBAND = 0.04f;
static constexpr float MAX_MOVE_DEG = 50.f;

static constexpr int SETTLE_MS = 300;
static constexpr int MIN_CONSECUTIVE = 2;
static constexpr int MIN_MOVE_MS = 100;

static constexpr float DEG2RAD = 3.14159265f / 180.f;
static constexpr float RAD2DEG = 180.f / 3.14159265f;

// ------------------------------------------------------------------------ axes

struct Axis {
    const char *name;
    ledc_channel_t ch;

    float dir;
    float limit_deg;

    std::atomic<float> dps;
    std::atomic<int> remaining_ms{0};
    std::atomic<int> turn{0};
    std::atomic<float> est_deg{0.f};
    std::atomic<uint32_t> stopped_ms{0};

    Axis(const char *n, ledc_channel_t c, float d, float s, float l)
        : name(n), ch(c), dir(d), limit_deg(l), dps(s) {}
};

static Axis g_yaw(
    "yaw", SERVO_YAW_CH, YAW_DIR, YAW_DPS, YAW_LIMIT_DEG
);

static Axis g_pitch(
    "pitch", SERVO_PITCH_CH, +1.f, PITCH_DPS, PITCH_LIMIT_DEG
);

static uint32_t now_ms()
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// -------------------------------------------------------------------- result

struct FaceBox {
    bool found = false;

    int x = 0;
    int y = 0;
    int size = 0;

    float score = 0.f;

    // Normalised errors in [-1, 1].
    // err_x > 0 = face right.
    // err_y > 0 = face below centre.
    float err_x = 0.f;
    float err_y = 0.f;
};

static void on_face(const FaceBox &f)
{
    if (f.found) {
        ESP_LOGI(
            TAG,
            "face: x=%d y=%d size=%d score=%.2f | err_x=%+.2f err_y=%+.2f",
            f.x, f.y, f.size, f.score, f.err_x, f.err_y
        );
    } else {
        ESP_LOGI(TAG, "no face");
    }
}

// -------------------------------------------------------------------- camera

static esp_err_t camera_init()
{
    camera_config_t cfg = {};

    cfg.ledc_channel = LEDC_CHANNEL_0;
    cfg.ledc_timer = LEDC_TIMER_0;

    cfg.pin_d0 = CAM_PIN_D0;
    cfg.pin_d1 = CAM_PIN_D1;
    cfg.pin_d2 = CAM_PIN_D2;
    cfg.pin_d3 = CAM_PIN_D3;
    cfg.pin_d4 = CAM_PIN_D4;
    cfg.pin_d5 = CAM_PIN_D5;
    cfg.pin_d6 = CAM_PIN_D6;
    cfg.pin_d7 = CAM_PIN_D7;

    cfg.pin_xclk = CAM_PIN_XCLK;
    cfg.pin_pclk = CAM_PIN_PCLK;
    cfg.pin_vsync = CAM_PIN_VSYNC;
    cfg.pin_href = CAM_PIN_HREF;

    cfg.pin_sccb_sda = CAM_PIN_SIOD;
    cfg.pin_sccb_scl = CAM_PIN_SIOC;

    cfg.pin_pwdn = CAM_PIN_PWDN;
    cfg.pin_reset = CAM_PIN_RESET;

    cfg.xclk_freq_hz = 20000000;

    cfg.pixel_format = PIXFORMAT_RGB565;
    cfg.frame_size = FRAMESIZE_QVGA;
    cfg.jpeg_quality = 12;

    cfg.fb_count = 2;
    cfg.fb_location = CAMERA_FB_IN_PSRAM;
    cfg.grab_mode = CAMERA_GRAB_LATEST;

    return esp_camera_init(&cfg);
}

// --------------------------------------------------------------------- servos

static uint32_t pulse_us_to_duty(float us)
{
    return (uint32_t)(
        ((uint64_t)lroundf(us) * SERVO_DUTY_STEPS) / SERVO_PERIOD_US
    );
}

// us <= 0 -> no PWM pulses.
static void servo_write_us(ledc_channel_t ch, float us)
{
    uint32_t duty = (us <= 0.f)
        ? 0
        : pulse_us_to_duty(std::clamp(us, 500.f, 2500.f));

    ledc_set_duty(SERVO_LEDC_MODE, ch, duty);
    ledc_update_duty(SERVO_LEDC_MODE, ch);
}

// Each servo has its own idle pulse.
static void servo_idle(const Axis &a)
{
    const float stop = (&a == &g_pitch)
        ? PITCH_STOP_US
        : STOP_US;

    servo_write_us(
        a.ch,
        STOP_BY_NO_PULSE ? 0.f : stop
    );
}

static void servo_init()
{
    ledc_timer_config_t t = {};

    t.speed_mode = SERVO_LEDC_MODE;
    t.duty_resolution = LEDC_TIMER_14_BIT;
    t.timer_num = SERVO_LEDC_TIMER;
    t.freq_hz = SERVO_FREQ_HZ;
    t.clk_cfg = LEDC_AUTO_CLK;

    ESP_ERROR_CHECK(ledc_timer_config(&t));

    const struct {
        int gpio;
        ledc_channel_t ch;
    } servos[] = {
        {SERVO_YAW_GPIO, SERVO_YAW_CH},
        {SERVO_PITCH_GPIO, SERVO_PITCH_CH}
    };

    for (const auto &s : servos) {
        ledc_channel_config_t c = {};

        c.gpio_num = s.gpio;
        c.speed_mode = SERVO_LEDC_MODE;
        c.channel = s.ch;
        c.timer_sel = SERVO_LEDC_TIMER;
        c.intr_type = LEDC_INTR_DISABLE;
        c.duty = pulse_us_to_duty(STOP_US);
        c.hpoint = 0;

        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
}

// --------------------------------------------------------------- servo control

// Called every SERVO_UPDATE_MS.
static void axis_step(Axis &a)
{
    int left = a.remaining_ms.load();

    if (left > 0) {

        float pulse;

        if (&a == &g_pitch) {

            // PITCH: use experimentally calibrated pulse values.
            //
            // Positive turn = UP.
            // Negative turn = DOWN.

            pulse = (a.turn.load() > 0)
                ? PITCH_UP_US
                : PITCH_DOWN_US;

        } else {

            // YAW: original control logic.
            pulse = STOP_US
                + a.turn.load() * a.dir * SPEED_US;
        }

        servo_write_us(a.ch, pulse);

        left -= SERVO_UPDATE_MS;

        if (left <= 0) {
            left = 0;
            a.stopped_ms.store(now_ms());
        }

        a.remaining_ms.store(left);

    } else {

        servo_idle(a);
    }
}

// Servo task.
static void servo_task(void *)
{
    TickType_t last = xTaskGetTickCount();

    while (true) {
        axis_step(g_yaw);
        axis_step(g_pitch);

        vTaskDelayUntil(
            &last,
            pdMS_TO_TICKS(SERVO_UPDATE_MS)
        );
    }
}

// --------------------------------------------------------------- movement logic

static float axis_request_move(Axis &a, float deg)
{
    const float dps = a.dps.load();

    if (!std::isfinite(dps) || dps <= 0.f) {
        ESP_LOGE(
            TAG,
            "%s: invalid speed estimate %.2f deg/s",
            a.name, dps
        );
        return 0.f;
    }

    // Convert degrees to movement time.
    const float travel_ms = fabsf(deg) * 1000.f / dps;

    const int frames = std::max(
        1,
        (int)ceilf(travel_ms / (float)SERVO_UPDATE_MS)
    );

    const int ms = std::max(
        MIN_MOVE_MS,
        frames * SERVO_UPDATE_MS + START_LAG_MS
    );

    // Update estimated position.
    const float estimated_pose = a.est_deg.load() + deg;
    a.est_deg.store(estimated_pose);

    a.turn.store(deg > 0.f ? +1 : -1);
    a.remaining_ms.store(ms);

    ESP_LOGI(
        TAG,
        "%s: turn %+.2f deg for %d ms "
        "(%d frames + %d ms start allowance, "
        "speed %.0f deg/s, estimated pose %+.1f deg)",
        a.name,
        deg,
        ms,
        frames,
        START_LAG_MS,
        dps,
        estimated_pose
    );

    return deg;
}

// Check whether the servo has finished moving and settled.
static bool axis_settled(const Axis &a)
{
    return
        a.remaining_ms.load() == 0 &&
        (uint32_t)(now_ms() - a.stopped_ms.load())
            >= (uint32_t)SETTLE_MS;
}

// ------------------------------------------------------------------- tracking

static void tracker_update(const FaceBox &f)
{
    static int seen = 0;

    static float last_abs[2] = {0.f, 0.f};
    static float last_off[2] = {0.f, 0.f};
    static float last_cmd[2] = {0.f, 0.f};

    static bool moved[2] = {false, false};
    static int worse[2] = {0, 0};

    if (!f.found) {
        seen = 0;
        moved[0] = moved[1] = false;
        return;
    }

    if (seen < MIN_CONSECUTIVE)
        ++seen;

    if (seen < MIN_CONSECUTIVE)
        return;

    // Normalised image error -> angular error.
    const float raw[2] = {
        RAD2DEG * atanf(
            f.err_x * tanf(0.5f * CAM_HFOV_DEG * DEG2RAD)
        ),

        RAD2DEG * atanf(
            f.err_y * tanf(0.5f * CAM_VFOV_DEG * DEG2RAD)
        )
    };

    const float norm[2] = {
        f.err_x,
        f.err_y
    };

    // Face right -> camera right.
    // Face below -> camera down.
    //
    // Positive pitch command means UP.
    // Therefore, face below produces a negative pitch command.

    const float to_move[2] = {
        +1.f,
        -1.f
    };

    Axis *axis[2] = {
        &g_yaw,
        &g_pitch
    };

    ESP_LOGI(
        TAG,
        "angle err: yaw %+.1f deg, pitch %+.1f deg",
        raw[0],
        raw[1]
    );

    for (int i = 0; i < 2; ++i) {

        const float off = to_move[i] * raw[i];

        if (moved[i]) {

            // Check whether the previous movement reduced the error.
            worse[i] = (fabsf(raw[i]) >= last_abs[i])
                ? worse[i] + 1
                : 0;

            if (worse[i] == 3) {
                ESP_LOGW(
                    TAG,
                    "%s error is NOT shrinking after 3 moves: "
                    "check direction or camera mounting",
                    axis[i]->name
                );
            }

            // Estimate actual camera movement from image changes.
            const float along =
                (last_off[i] - off) *
                (last_cmd[i] > 0.f ? 1.f : -1.f);

            const float observed_signed =
                (last_cmd[i] > 0.f)
                    ? along
                    : -along;

            const float estimated = axis[i]->est_deg.load();

            const float corrected_estimate = std::clamp(
                estimated + observed_signed - last_cmd[i],
                -axis[i]->limit_deg,
                axis[i]->limit_deg
            );

            axis[i]->est_deg.store(corrected_estimate);

            ESP_LOGI(
                TAG,
                "%s: requested %+.1f deg, image-estimated movement "
                "%+.1f deg, corrected pose %+.1f deg",
                axis[i]->name,
                last_cmd[i],
                observed_signed,
                corrected_estimate
            );

            // Adapt estimated rotational speed.
            const float ratio = along / fabsf(last_cmd[i]);

            if (
                ADAPT_SPEED &&
                fabsf(last_cmd[i]) >= 2.f &&
                ratio > 0.1f
            ) {
                const float r = std::clamp(ratio, 0.25f, 2.5f);

                const float new_dps = std::clamp(
                    axis[i]->dps.load() *
                    (1.f - ADAPT_RATE + ADAPT_RATE * r),
                    DPS_MIN,
                    DPS_MAX
                );

                axis[i]->dps.store(new_dps);

                ESP_LOGI(
                    TAG,
                    "%s: asked %.1f deg, turned %.1f deg "
                    "-> speed estimate now %.0f deg/s",
                    axis[i]->name,
                    fabsf(last_cmd[i]),
                    along,
                    new_dps
                );
            }

        } else {

            worse[i] = 0;
        }

        last_abs[i] = fabsf(raw[i]);

        moved[i] = false;

        // Face already centred.
        if (fabsf(norm[i]) <= DEADBAND) {

            ESP_LOGI(
                TAG,
                "%s: inside deadband "
                "(normalised error=%+.3f, threshold=%.3f)",
                axis[i]->name,
                norm[i],
                DEADBAND
            );

            continue;
        }

        // Proportional controller.
        const float requested_deg = KP * off;

        // Limit individual movement bursts.
        const float limited_deg = std::clamp(
            requested_deg,
            -MAX_MOVE_DEG,
            MAX_MOVE_DEG
        );

        ESP_LOGI(
            TAG,
            "%s: off=%+.2f deg, requesting %+.2f deg",
            axis[i]->name,
            off,
            limited_deg
        );

        const float cmd = axis_request_move(
            *axis[i],
            limited_deg
        );

        moved[i] = (cmd != 0.f);

        last_off[i] = off;
        last_cmd[i] = cmd;
    }
}

// ----------------------------------------------------------------- detection

static FaceBox pick_biggest_face(
    const std::list<dl::detect::result_t> &results,
    int frame_w,
    int frame_h
)
{
    FaceBox best;
    int best_area = 0;

    for (const auto &r : results) {

        int x1 = r.box[0];
        int y1 = r.box[1];
        int x2 = r.box[2];
        int y2 = r.box[3];

        int w = x2 - x1;
        int h = y2 - y1;

        if (w <= 0 || h <= 0 || w * h <= best_area)
            continue;

        best_area = w * h;

        // Square around the same centre.
        int side = std::max(w, h);

        int cx = (x1 + x2) / 2;
        int cy = (y1 + y2) / 2;

        int sx = std::clamp(
            cx - side / 2,
            0,
            std::max(0, frame_w - 1)
        );

        int sy = std::clamp(
            cy - side / 2,
            0,
            std::max(0, frame_h - 1)
        );

        side = std::min({
            side,
            frame_w - sx,
            frame_h - sy
        });

        best.found = true;

        best.x = sx;
        best.y = sy;
        best.size = side;
        best.score = r.score;

        best.err_x =
            (cx - frame_w / 2.0f) / (frame_w / 2.0f);

        best.err_y =
            (cy - frame_h / 2.0f) / (frame_h / 2.0f);
    }

    return best;
}

// ---------------------------------------------------------------- detection task

static void face_task(void *)
{
    HumanFaceDetectMSR01 stage1(
        0.1F, 0.5F, 10, 0.2F
    );

    HumanFaceDetectMNP01 stage2(
        0.5F, 0.3F, 5
    );

    while (true) {

        camera_fb_t *fb = esp_camera_fb_get();

        if (!fb) {
            ESP_LOGW(TAG, "frame grab failed");
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Only analyse frames when both servos are stationary.
        if (
            !axis_settled(g_yaw) ||
            !axis_settled(g_pitch)
        ) {
            esp_camera_fb_return(fb);
            vTaskDelay(1);
            continue;
        }

        const int w = fb->width;
        const int h = fb->height;

        FaceBox face;

        std::list<dl::detect::result_t> &candidates =
            stage1.infer(
                (uint16_t *)fb->buf,
                {h, w, 3}
            );

        if (!candidates.empty()) {

            std::list<dl::detect::result_t> &results =
                stage2.infer(
                    (uint16_t *)fb->buf,
                    {h, w, 3},
                    candidates
                );

            face = pick_biggest_face(results, w, h);
        }

        esp_camera_fb_return(fb);

        on_face(face);

        tracker_update(face);

        vTaskDelay(1);
    }
}

// ------------------------------------------------------------------ boot test

static void servo_test_sweep()
{
    ESP_LOGI(
        TAG,
        "TEST: stopping both servos for 3 seconds"
    );

    servo_idle(g_yaw);
    servo_idle(g_pitch);

    vTaskDelay(pdMS_TO_TICKS(3000));

    static const float offsets[] = {
        30.f, 60.f, 100.f, 150.f, 200.f
    };

    for (float off : offsets) {

        for (int sgn = +1; sgn >= -1; sgn -= 2) {

            const float us = STOP_US + sgn * off;

            ESP_LOGI(
                TAG,
                "TEST: %.0f us for 1 second",
                us
            );

            servo_write_us(g_yaw.ch, us);
            servo_write_us(g_pitch.ch, us);

            vTaskDelay(pdMS_TO_TICKS(1000));

            servo_idle(g_yaw);
            servo_idle(g_pitch);

            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    ESP_LOGI(TAG, "TEST done.");
}

// ------------------------------------------------------------------ application

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Initialising servos...");

    servo_init();

    ESP_LOGI(
        TAG,
        "PITCH calibration: UP=%0.f STOP=%0.f DOWN=%0.f us",
        PITCH_UP_US,
        PITCH_STOP_US,
        PITCH_DOWN_US
    );

    if (RUN_SERVO_TEST_AT_BOOT) {
        servo_test_sweep();
    }

    esp_err_t err = camera_init();

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "camera init failed: 0x%x",
            err
        );
        return;
    }

    ESP_LOGI(TAG, "Camera initialised.");
    ESP_LOGI(TAG, "Starting face tracking...");

    // Servo task: core 0.
    xTaskCreatePinnedToCore(
        servo_task,
        "servo_task",
        3 * 1024,
        nullptr,
        6,
        nullptr,
        0
    );

    // Face detection task: core 1.
    xTaskCreatePinnedToCore(
        face_task,
        "face_task",
        8 * 1024,
        nullptr,
        5,
        nullptr,
        1
    );
}
