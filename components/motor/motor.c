#include "motor.h"
#include "board_pins.h"

#include <math.h>
#include "driver/mcpwm_prelude.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "motor";

#define RES_HZ      10000000u
#define PERIOD      (RES_HZ / MOTOR_PWM_HZ)   /* 500 ticks */

enum { GL = 0, GR = 1 };

typedef struct {
    mcpwm_oper_handle_t oper;
    mcpwm_cmpr_handle_t cmp[2];
    mcpwm_gen_handle_t gen[2];
    esp_timer_handle_t jog_timer;
    motor_state_t state;
    float duty;
} motor_t;

static const int s_pins[NUM_BRANCHES][2] = {
    {PIN_M1_L, PIN_M1_R}, {PIN_M2_L, PIN_M2_R}, {PIN_M3_L, PIN_M3_R},
};

static mcpwm_timer_handle_t s_timer;
static motor_t s_m[NUM_BRANCHES];
static SemaphoreHandle_t s_lock;
static bool s_enabled;

static inline void force(motor_t *mt, int g, int level) /* level -1 = release */
{
    mcpwm_generator_set_force_level(mt->gen[g], level, true);
}

static void apply_coast(motor_t *mt)
{
    force(mt, GL, 0);
    force(mt, GR, 0);
    mt->state = MOTOR_COAST;
    mt->duty = 0;
}

static void apply_brake(motor_t *mt)
{
    force(mt, GL, 1);
    force(mt, GR, 1);
    mt->state = MOTOR_BRAKE;
    mt->duty = 0;
}

static void jog_cb(void *arg)
{
    motor_brake((int)(intptr_t)arg);
}

esp_err_t motor_init(void)
{
    s_lock = xSemaphoreCreateMutex();

    mcpwm_timer_config_t tc = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = RES_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = PERIOD,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&tc, &s_timer));

    for (int i = 0; i < NUM_BRANCHES; i++) {
        motor_t *mt = &s_m[i];
        mcpwm_operator_config_t oc = {.group_id = 0};
        ESP_ERROR_CHECK(mcpwm_new_operator(&oc, &mt->oper));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(mt->oper, s_timer));

        for (int g = 0; g < 2; g++) {
            mcpwm_comparator_config_t cc = {.flags.update_cmp_on_tez = true};
            ESP_ERROR_CHECK(mcpwm_new_comparator(mt->oper, &cc, &mt->cmp[g]));
            ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(mt->cmp[g], 0));

            mcpwm_generator_config_t gc = {.gen_gpio_num = s_pins[i][g]};
            ESP_ERROR_CHECK(mcpwm_new_generator(mt->oper, &gc, &mt->gen[g]));
            /* Force low immediately: rail is off. */
            force(mt, g, 0);
            /* LOW from period start until compare (= drive time), then HIGH (brake). */
            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(mt->gen[g],
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                             MCPWM_GEN_ACTION_LOW)));
            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(mt->gen[g],
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, mt->cmp[g],
                                               MCPWM_GEN_ACTION_HIGH)));
        }
        mt->state = MOTOR_COAST;

        esp_timer_create_args_t ta = {
            .callback = jog_cb,
            .arg = (void *)(intptr_t)i,
            .name = "mjog",
        };
        ESP_ERROR_CHECK(esp_timer_create(&ta, &mt->jog_timer));
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(s_timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP));
    s_enabled = false;
    ESP_LOGI(TAG, "init: %d Hz, %u ticks", MOTOR_PWM_HZ, (unsigned)PERIOD);
    return ESP_OK;
}

void motor_enable(bool rail_on)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < NUM_BRANCHES; i++) {
        esp_timer_stop(s_m[i].jog_timer);
        apply_coast(&s_m[i]);
    }
    s_enabled = rail_on;
    xSemaphoreGive(s_lock);
}

bool motor_is_enabled(void) { return s_enabled; }

esp_err_t motor_coast(int m)
{
    if (m < 0 || m >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    apply_coast(&s_m[m]);
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

void motor_all_coast(void)
{
    for (int i = 0; i < NUM_BRANCHES; i++) {
        motor_coast(i);
    }
}

esp_err_t motor_brake(int m)
{
    if (m < 0 || m >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (s_enabled) {
        apply_brake(&s_m[m]);
        err = ESP_OK;
    }
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t motor_set_duty(int m, float duty)
{
    if (m < 0 || m >= NUM_BRANCHES || isnan(duty)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (duty > MOTOR_MAX_DUTY) {
        duty = MOTOR_MAX_DUTY;
    }
    if (duty < -MOTOR_MAX_DUTY) {
        duty = -MOTOR_MAX_DUTY;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_enabled) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    motor_t *mt = &s_m[m];
    uint32_t ticks = (uint32_t)lroundf(fabsf(duty) * PERIOD);
    if (ticks < 2) {
        apply_brake(mt);
    } else {
        int pwm = duty > 0 ? GL : GR;
        int hold = duty > 0 ? GR : GL;
        mcpwm_comparator_set_compare_value(mt->cmp[pwm], ticks);
        force(mt, hold, 1);
        force(mt, pwm, -1);
        mt->state = MOTOR_DRIVE;
        mt->duty = duty;
    }
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t motor_jog(int m, float duty, uint32_t ms)
{
    if (m < 0 || m >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_timer_stop(s_m[m].jog_timer);
    esp_err_t err = motor_set_duty(m, duty);
    if (err == ESP_OK) {
        esp_timer_start_once(s_m[m].jog_timer, (uint64_t)ms * 1000u);
    }
    return err;
}

motor_state_t motor_get_state(int m, float *duty)
{
    if (m < 0 || m >= NUM_BRANCHES) {
        return MOTOR_COAST;
    }
    if (duty) {
        *duty = s_m[m].duty;
    }
    return s_m[m].state;
}
