/*
 * Copyright (c) 2022 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT pixart_pmw3610_alt

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/input/input.h>
#include <zephyr/pm/device.h>
#include <zmk/keymap.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include "pmw3610.h"
#include "pmw3610_control.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pmw3610, CONFIG_PMW3610_ALT_LOG_LEVEL);

//////// Sensor initialization steps definition //////////
// init is done in non-blocking manner (i.e., async), a //
// delayable work is defined for this purpose           //
enum pmw3610_init_step {
    ASYNC_INIT_STEP_POWER_UP,  // reset cs line and assert power-up reset
    ASYNC_INIT_STEP_CLEAR_OB1, // clear observation1 register for self-test check
    ASYNC_INIT_STEP_CHECK_OB1, // check the value of observation1 register after self-test check
    ASYNC_INIT_STEP_CONFIGURE, // set other registes like cpi and donwshift time (run, rest1, rest2)
                               // and clear motion registers

    ASYNC_INIT_STEP_COUNT // end flag
};

/* Timings (in ms) needed in between steps to allow each step finishes succussfully. */
// - Since MCU is not involved in the sensor init process, i is allowed to do other tasks.
//   Thus, k_sleep or delayed schedule can be used.
static const int32_t async_init_delay[ASYNC_INIT_STEP_COUNT] = {
    [ASYNC_INIT_STEP_POWER_UP] = 10 + CONFIG_PMW3610_ALT_INIT_POWER_UP_EXTRA_DELAY_MS, // >10ms needed
    [ASYNC_INIT_STEP_CLEAR_OB1] = 200, // 150 us required, test shows too short,
                                       // also power-up reset is added in this step, thus using 50 ms
    [ASYNC_INIT_STEP_CHECK_OB1] = 50,  // 10 ms required in spec,
                                       // test shows too short,
                                       // especially when integrated with display,
                                       // > 50ms is needed
    [ASYNC_INIT_STEP_CONFIGURE] = 0,
};

static int pmw3610_async_init_power_up(const struct device *dev);
static int pmw3610_async_init_clear_ob1(const struct device *dev);
static int pmw3610_async_init_check_ob1(const struct device *dev);
static int pmw3610_async_init_configure(const struct device *dev);

static int (*const async_init_fn[ASYNC_INIT_STEP_COUNT])(const struct device *dev) = {
    [ASYNC_INIT_STEP_POWER_UP] = pmw3610_async_init_power_up,
    [ASYNC_INIT_STEP_CLEAR_OB1] = pmw3610_async_init_clear_ob1,
    [ASYNC_INIT_STEP_CHECK_OB1] = pmw3610_async_init_check_ob1,
    [ASYNC_INIT_STEP_CONFIGURE] = pmw3610_async_init_configure,
};

//////// Function definitions //////////


#define PMW3610_INERTIA_FP_SHIFT 8
#define PMW3610_GESTURE_TIMEOUT_MS 80

static inline int32_t pmw3610_scale_fp(int32_t val, uint32_t pct) {
  return (int32_t)(((int64_t)val * (int64_t)pct) / 100);
}

static inline int32_t pmw3610_scale_basis_points(int32_t val, uint32_t bp) {
  return (int32_t)(((int64_t)val * (int64_t)bp) / 10000);
}

static inline int32_t pmw3610_decay_velocity(
    int32_t val, const struct pixart_config *config) {
  if (config->inertial_scroll_decay_basis_points > 0) {
    return pmw3610_scale_basis_points(
        val, config->inertial_scroll_decay_basis_points);
  }
  return pmw3610_scale_fp(val, config->inertial_scroll_decay_pct);
}

static bool pmw3610_supports_inertia(const struct device *dev) {
  const struct pixart_config *config = dev->config;
  return config->inertial_scroll;
}

static bool pmw3610_is_scroll_layer(const struct device *dev) {
  const struct pixart_config *config = dev->config;

  if (config->inertial_scroll_layer_count == 0) {
    return true;
  }

#if !IS_ENABLED(CONFIG_ZMK_SPLIT) || IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
  for (size_t i = 0; i < config->inertial_scroll_layer_count; i++) {
    if (zmk_keymap_layer_active(config->inertial_scroll_layers[i])) {
      return true;
    }
  }
  return false;
#else
  for (size_t i = 0; i < config->inertial_scroll_layer_count; i++) {
    if (pmw3610_control_remote_layer_active(config->inertial_scroll_layers[i])) {
      return true;
    }
  }
  return false;
#endif
}

bool pmw3610_inertial_scroll_is_enabled(const struct device *dev) {
  const struct pixart_config *config = dev->config;

  if (!config->inertial_scroll) {
    return false;
  }

  if (!pmw3610_control_get(PMW3610_CONTROL_INERTIA)) {
    return false;
  }

  return pmw3610_is_scroll_layer(dev);
}

bool pmw3610_vertical_scroll_direction_is_inverted(const struct device *dev) {
  const struct pixart_config *config = dev->config;
  if (!config->inertial_scroll && !config->scroll_direction_toggle) {
    return false;
  }
  if (!pmw3610_is_scroll_layer(dev)) {
    return false;
  }
  return pmw3610_control_get(PMW3610_CONTROL_VERTICAL_DIRECTION);
}

bool pmw3610_horizontal_scroll_direction_is_inverted(
    const struct device *dev) {
  const struct pixart_config *config = dev->config;
  if (!config->inertial_scroll && !config->scroll_direction_toggle) {
    return false;
  }
  if (!pmw3610_is_scroll_layer(dev)) {
    return false;
  }
  return pmw3610_control_get(PMW3610_CONTROL_HORIZONTAL_DIRECTION);
}

static void pmw3610_stop_inertia(struct pixart_data *data) {
  k_work_cancel_delayable(&data->inertia_work);
  data->inertia_x = 0;
  data->inertia_y = 0;
  data->inertia_accum_x = 0;
  data->inertia_accum_y = 0;
  data->inertia_start_time = 0;
}

static void pmw3610_reset_gesture_velocity(struct pixart_data *data) {
  data->gesture_vx = 0;
  data->gesture_vy = 0;
  data->last_motion_time = 0;
}

static int pmw3610_set_interrupt(const struct device *dev, const bool en);

static void pmw3610_reset_micro_motion(struct pixart_data *data) {
  data->micro_x_pending = 0;
  data->micro_y_pending = 0;
  data->micro_x_last_motion_ms = 0;
  data->micro_y_last_motion_ms = 0;
  data->micro_x_direction = 0;
  data->micro_y_direction = 0;
  data->drift_x_pending = 0;
  data->drift_y_pending = 0;
  data->drift_last_motion_ms = 0;
}

static int16_t pmw3610_drift_axis(int16_t value, int16_t *pending,
                                  uint16_t threshold, bool small) {
  if (value == 0) {
    return 0;
  }

  /* A reversal cancels what was held: back-and-forth jitter never escapes. */
  if ((*pending > 0 && value < 0) || (*pending < 0 && value > 0)) {
    *pending = 0;
  }

  if (!small) {
    int16_t out = value + *pending;
    *pending = 0;
    return out;
  }

  *pending += value;
  if (abs(*pending) <= threshold) {
    return 0;
  }

  int16_t out = *pending;
  *pending = 0;
  return out;
}

/*
 * Drift filter. Sub-threshold samples are held per axis instead of being
 * discarded, and released once the same direction exceeds the threshold, so
 * slow deliberate motion keeps its full distance. Held motion is dropped on a
 * direction reversal or after motion-threshold-timeout-ms without motion,
 * which is what removes isolated drift counts.
 */
static void pmw3610_apply_motion_threshold(const struct device *dev,
                                           int16_t *x, int16_t *y, int64_t now) {
  struct pixart_data *data = dev->data;
  const struct pixart_config *config = dev->config;
  uint16_t threshold = config->motion_threshold;

  if (threshold == 0) {
    return;
  }

  if (data->drift_last_motion_ms > 0 &&
      now - data->drift_last_motion_ms > config->motion_threshold_timeout_ms) {
    data->drift_x_pending = 0;
    data->drift_y_pending = 0;
  }
  if (*x != 0 || *y != 0) {
    data->drift_last_motion_ms = now;
  }

  bool small = abs(*x) <= threshold && abs(*y) <= threshold;
  *x = pmw3610_drift_axis(*x, &data->drift_x_pending, threshold, small);
  *y = pmw3610_drift_axis(*y, &data->drift_y_pending, threshold, small);
}

/*
 * Low-speed stabilizer: hold an isolated +/-1 reversal against an established
 * direction until it is confirmed, and cancel it if it bounces back. Distance
 * of genuine motion is preserved.
 */
static int16_t pmw3610_stabilize_micro_axis(
    int16_t value, int16_t *pending, int8_t *direction,
    int64_t *last_motion_ms, const struct pixart_config *config, int64_t now) {
  if (*last_motion_ms > 0 &&
      now - *last_motion_ms > config->low_speed_stabilizer_timeout_ms) {
    *pending = 0;
    *direction = 0;
  }

  if (value == 0) {
    return 0;
  }

  *last_motion_ms = now;
  int8_t value_direction = value > 0 ? 1 : -1;

  if (*direction == 0 || abs(value) > config->low_speed_stabilizer_threshold ||
      *direction == value_direction) {
    *pending = 0;
    *direction = value_direction;
    return value;
  }

  if (*pending != 0 &&
      ((*pending > 0 && value < 0) || (*pending < 0 && value > 0))) {
    *pending += value;
    return 0;
  }

  *pending += value;
  if (abs(*pending) <= config->low_speed_stabilizer_threshold) {
    return 0;
  }

  int16_t stabilized = *pending;
  *pending = 0;
  *direction = stabilized > 0 ? 1 : -1;
  return stabilized;
}

static void pmw3610_apply_low_speed_stabilizer(const struct device *dev,
                                               int16_t *x, int16_t *y) {
  struct pixart_data *data = dev->data;
  const struct pixart_config *config = dev->config;

  if (!config->low_speed_stabilizer) {
    return;
  }

  int64_t now = k_uptime_get();
  *x = pmw3610_stabilize_micro_axis(*x, &data->micro_x_pending,
                                    &data->micro_x_direction,
                                    &data->micro_x_last_motion_ms, config, now);
  *y = pmw3610_stabilize_micro_axis(*y, &data->micro_y_pending,
                                    &data->micro_y_direction,
                                    &data->micro_y_last_motion_ms, config, now);
}

/*
 * Restart the sensor from power-up reset. Used after repeated SPI failures,
 * a FAULT flag or a motion IRQ that stays asserted without MOT data, so a
 * wedged sensor cannot keep emitting stale or corrupted motion.
 */
static void pmw3610_begin_recovery(struct pixart_data *data) {
  const struct device *dev = data->dev;

  if (!data->ready) {
    return;
  }

  LOG_WRN("Restarting PMW3610");
  data->ready = false;
  pmw3610_set_interrupt(dev, false);
  k_work_cancel_delayable(&data->trigger_work);
  data->dx = 0;
  data->dy = 0;
  data->report_error_count = 0;
  data->no_motion_irq_count = 0;
  data->no_motion_irq_since_ms = 0;
  pmw3610_stop_inertia(data);
  pmw3610_reset_gesture_velocity(data);
  pmw3610_reset_micro_motion(data);
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
  data->last_smp_time = 0;
  data->last_rpt_time = 0;
#endif
  data->sw_smart_flag = false;
  data->async_init_step = ASYNC_INIT_STEP_POWER_UP;
  data->init_retries = 0;
  k_work_reschedule(&data->init_work, K_MSEC(CONFIG_PMW3610_ALT_RECOVERY_DELAY_MS));
}

static void pmw3610_update_inertia_from_motion(
    struct pixart_data *data, const struct pixart_config *config,
    int16_t dx, int16_t dy, int64_t now) {
  int64_t dt_ms = (data->last_motion_time > 0) ? (now - data->last_motion_time) : 0;
  data->last_motion_time = now;

  if (dt_ms > PMW3610_GESTURE_TIMEOUT_MS) {
    pmw3610_reset_gesture_velocity(data);
    dt_ms = 0;
  }

  uint32_t norm_period_ms = 8;
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
  if (CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > norm_period_ms) {
    norm_period_ms = CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN;
  }
#endif

  int32_t inst_vx = ((int32_t)dx << PMW3610_INERTIA_FP_SHIFT);
  int32_t inst_vy = ((int32_t)dy << PMW3610_INERTIA_FP_SHIFT);

  if (dt_ms > 0 && dt_ms != norm_period_ms) {
    inst_vx = (int32_t)(((int64_t)inst_vx * (int64_t)norm_period_ms) / dt_ms);
    inst_vy = (int32_t)(((int64_t)inst_vy * (int64_t)norm_period_ms) / dt_ms);
  }

  if (data->gesture_vx == 0 && data->gesture_vy == 0) {
    data->gesture_vx = inst_vx;
    data->gesture_vy = inst_vy;
  } else {
    data->gesture_vx = (data->gesture_vx * 3 + inst_vx) / 4;
    data->gesture_vy = (data->gesture_vy * 3 + inst_vy) / 4;
  }

  int32_t init_vx = pmw3610_scale_fp(data->gesture_vx, config->inertial_scroll_gain_pct);
  int32_t init_vy = pmw3610_scale_fp(data->gesture_vy, config->inertial_scroll_gain_pct);

  int32_t max_vel = (int32_t)config->inertial_scroll_max_velocity << PMW3610_INERTIA_FP_SHIFT;
  if (max_vel > 0) {
    init_vx = CLAMP(init_vx, -max_vel, max_vel);
    init_vy = CLAMP(init_vy, -max_vel, max_vel);
  }

  int32_t thresh = (int32_t)config->inertial_scroll_threshold;
  if (abs(init_vx) >= thresh || abs(init_vy) >= thresh) {
    data->inertia_x = init_vx;
    data->inertia_y = init_vy;
    data->inertia_accum_x = 0;
    data->inertia_accum_y = 0;
    data->inertia_start_time = now;

    k_work_reschedule(&data->inertia_work, K_MSEC(config->inertial_scroll_interval_ms));
  }
}

static void pmw3610_inertia_work_callback(struct k_work *work) {
  struct k_work_delayable *delayable = (struct k_work_delayable *)work;
  struct pixart_data *data =
      CONTAINER_OF(delayable, struct pixart_data, inertia_work);
  const struct device *dev = data->dev;
  const struct pixart_config *config = dev->config;

  if (!pmw3610_inertial_scroll_is_enabled(dev)) {
    pmw3610_stop_inertia(data);
    pmw3610_reset_gesture_velocity(data);
    return;
  }

  int32_t vx = data->inertia_x;
  int32_t vy = data->inertia_y;

  if (vx == 0 && vy == 0) {
    return;
  }

  int64_t now = k_uptime_get();
  int64_t elapsed_ms = now - data->inertia_start_time;

  if (config->inertial_scroll_max_duration_ms > 0 &&
      elapsed_ms >= config->inertial_scroll_max_duration_ms) {
    data->inertia_x = 0;
    data->inertia_y = 0;
    return;
  }

  vx = pmw3610_decay_velocity(vx, config);
  vy = pmw3610_decay_velocity(vy, config);

  if (config->inertial_scroll_fade_duration_ms > 0 &&
      config->inertial_scroll_max_duration_ms > config->inertial_scroll_fade_duration_ms) {
    int64_t fade_start =
        config->inertial_scroll_max_duration_ms - config->inertial_scroll_fade_duration_ms;
    if (elapsed_ms > fade_start) {
      int64_t remaining = config->inertial_scroll_max_duration_ms - elapsed_ms;
      if (remaining <= 0) {
        vx = 0;
        vy = 0;
      } else {
        vx = (int32_t)(((int64_t)vx * remaining) / config->inertial_scroll_fade_duration_ms);
        vy = (int32_t)(((int64_t)vy * remaining) / config->inertial_scroll_fade_duration_ms);
      }
    }
  }

  int32_t thresh = (int32_t)config->inertial_scroll_threshold;
  if (abs(vx) < thresh && abs(vy) < thresh) {
    data->inertia_x = 0;
    data->inertia_y = 0;
    return;
  }

  data->inertia_x = vx;
  data->inertia_y = vy;

  data->inertia_accum_x += vx;
  data->inertia_accum_y += vy;

  int16_t sx = (int16_t)(data->inertia_accum_x >> PMW3610_INERTIA_FP_SHIFT);
  int16_t sy = (int16_t)(data->inertia_accum_y >> PMW3610_INERTIA_FP_SHIFT);

  if (sx != 0) {
    data->inertia_accum_x -= ((int32_t)sx << PMW3610_INERTIA_FP_SHIFT);
  }
  if (sy != 0) {
    data->inertia_accum_y -= ((int32_t)sy << PMW3610_INERTIA_FP_SHIFT);
  }

  if (sx != 0 || sy != 0) {
    if (sx != 0) {
      input_report(dev, config->evt_type, config->x_input_code, sx, (sy == 0), K_NO_WAIT);
    }
    if (sy != 0) {
      input_report(dev, config->evt_type, config->y_input_code, sy, true, K_NO_WAIT);
    }
  }

  k_work_reschedule(&data->inertia_work, K_MSEC(config->inertial_scroll_interval_ms));
}

static int pmw3610_write_reg(const struct device *dev, uint8_t addr, uint8_t value);

static int pmw3610_read(const struct device *dev, uint8_t addr, uint8_t *value, uint8_t len) {
	const struct pixart_config *cfg = dev->config;
	struct pixart_data *data = dev->data;
	struct spi_config read_config = cfg->spi.config;
	const struct spi_buf tx_buf = { .buf = &addr, .len = sizeof(addr) };
	const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1 };
	struct spi_buf rx_buf = { .buf = value, .len = len };
	const struct spi_buf_set rx = { .buffers = &rx_buf, .count = 1 };

	/*
	 * PMW3610 needs tSRAD between the address byte and the first data byte
	 * while CS stays asserted. A single transceive gives no such gap, which
	 * can shift the burst by a bit on the 3-wire bus and produce garbage
	 * deltas. Split the transfer, hold CS and the bus, then release.
	 */
	read_config.operation |= SPI_HOLD_ON_CS | SPI_LOCK_ON;
	k_mutex_lock(&data->spi_mutex, K_FOREVER);

	int err = pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
	if (err) {
		k_mutex_unlock(&data->spi_mutex);
		return err;
	}
	k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

	err = spi_write(cfg->spi.bus, &read_config, &tx);
	if (!err) {
		k_busy_wait(T_SRAD_DELAY_US);
		err = spi_read(cfg->spi.bus, &read_config, &rx);
	}

	int release_err = spi_release(cfg->spi.bus, &read_config);
	int disable_err = pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ,
	                                    PMW3610_SPI_CLOCK_CMD_DISABLE);
	k_mutex_unlock(&data->spi_mutex);

	if (err) {
		return err;
	}
	return release_err ? release_err : disable_err;
}

static int pmw3610_read_reg(const struct device *dev, uint8_t addr, uint8_t *value) {
	return pmw3610_read(dev, addr, value, 1);
}

static int pmw3610_write_reg(const struct device *dev, uint8_t addr, uint8_t value) {
	const struct pixart_config *cfg = dev->config;
	uint8_t write_buf[] = {addr | SPI_WRITE_BIT, value};
	const struct spi_buf tx_buf = { .buf = write_buf, .len = sizeof(write_buf), };
	const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1, };
	int err = spi_write_dt(&cfg->spi, &tx);
	if (!err) {
		/* PMW3610 requires tSWW before the next SPI command. */
		k_busy_wait(T_SWW_DELAY_US);
	}
	return err;
}

static int pmw3610_write(const struct device *dev, uint8_t reg, uint8_t val) {
    struct pixart_data *data = dev->data;
    k_mutex_lock(&data->spi_mutex, K_FOREVER);

    int err = pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    if (err) {
        k_mutex_unlock(&data->spi_mutex);
        return err;
    }
    k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

    err = pmw3610_write_reg(dev, reg, val);
    int disable_err =
        pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    k_mutex_unlock(&data->spi_mutex);

    return err ? err : disable_err;
}

static int pmw3610_set_cpi(const struct device *dev, uint32_t cpi, 
                           bool swap_xy, bool inv_x, bool inv_y) {
    /* Set resolution with CPI step of 200 cpi
     * 0x1: 200 cpi (minimum cpi)
     * 0x2: 400 cpi
     * 0x3: 600 cpi
     * :
     */

    if ((cpi > PMW3610_MAX_CPI) || (cpi < PMW3610_MIN_CPI)) {
        LOG_ERR("CPI value %u out of range", cpi);
        return -EINVAL;
    }

    uint8_t value = 0x00;
    int err = 0;

    LOG_INF("Setting cpi: %d", cpi);
    // Convert CPI to register value
    // Set prefered RES_STEP
    //   BIT 4-0: CPI
    uint8_t cpi_val = cpi / 200;
    value = (value & 0xE0) | (cpi_val & 0x1F);

    // Convert axis to register value
    // Set prefered RES_STEP
    //   BIT 7: SWAP_XY
    //   BIT 6: INV_X
    //   BIT 5: INV_Y
    LOG_INF("Setting axis swap_xy: %s inv_x: %s inv_y: %s", 
            swap_xy ? "yes" : "no", inv_x ? "yes" : "no", inv_y ? "yes" : "no");

#if IS_ENABLED(CONFIG_PMW3610_ALT_SWAP_XY)
    value |= (1 << 7);
#else
    if (swap_xy) { value |= (1 << 7); } else { value &= ~(1 << 7); }
#endif
#if IS_ENABLED(CONFIG_PMW3610_ALT_INVERT_X)
    value |= (1 << 6);
#else
    if (inv_x) { value |= (1 << 6); } else { value &= ~(1 << 6); }
#endif
#if IS_ENABLED(CONFIG_PMW3610_ALT_INVERT_Y)
    value |= (1 << 5);
#else
    if (inv_y) { value |= (1 << 5); } else { value &= ~(1 << 5); }
#endif

    LOG_INF("Setting CPI to %u (reg value 0x%x)", cpi, value);

    /* set the cpi */
    uint8_t addr[] = {0x7F, PMW3610_REG_RES_STEP, 0x7F};
    uint8_t data[] = {0xFF, value,                0x00};

    struct pixart_data *drv_data = dev->data;
    k_mutex_lock(&drv_data->spi_mutex, K_FOREVER);

	pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
	k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

    /* Write data */
    for (size_t i = 0; i < sizeof(data); i++) {
        err = pmw3610_write_reg(dev, addr[i], data[i]);
        if (err) {
            LOG_ERR("Burst write failed on SPI write (data)");
            break;
        }
    }
    pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    k_mutex_unlock(&drv_data->spi_mutex);

    if (err) {
        LOG_ERR("Failed to set CPI");
        return err;
    }

    return 0;
}

/* Set sampling rate in each mode (in ms) */
static int pmw3610_set_sample_time(const struct device *dev, uint8_t reg_addr, uint32_t sample_time) {
    uint32_t maxtime = 2550;
    uint32_t mintime = 10;
    if ((sample_time > maxtime) || (sample_time < mintime)) {
        LOG_WRN("Sample time %u out of range [%u, %u]", sample_time, mintime, maxtime);
        return -EINVAL;
    }

    uint8_t value = sample_time / mintime;
    LOG_INF("Set sample time to %u ms (reg value: 0x%x)", sample_time, value);

    /* The sample time is (reg_value * mintime ) ms. 0x00 is rounded to 0x1 */
    int err = pmw3610_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change sample time");
    }

    return err;
}

/* Set downshift time in ms. */
// NOTE: The unit of run-mode downshift is related to pos mode rate, which is hard coded to be 4 ms
// The pos-mode rate is configured in pmw3610_async_init_configure
static int pmw3610_set_downshift_time(const struct device *dev, uint8_t reg_addr, uint32_t time) {
    uint32_t maxtime;
    uint32_t mintime;

    switch (reg_addr) {
    case PMW3610_REG_RUN_DOWNSHIFT:
        /*
         * Run downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                      * 8 * pos-rate (fixed to 4ms)
         */
        maxtime = 8160; // 32 * 255;
        mintime = 32; // hard-coded in pmw3610_async_init_configure
        break;

    case PMW3610_REG_REST1_DOWNSHIFT:
        /*
         * Rest1 downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                        * 16 * Rest1_sample_period (default 40 ms)
         */
        maxtime = 255 * 16 * CONFIG_PMW3610_ALT_REST1_SAMPLE_TIME_MS;
        mintime = 16 * CONFIG_PMW3610_ALT_REST1_SAMPLE_TIME_MS;
        break;

    case PMW3610_REG_REST2_DOWNSHIFT:
        /*
         * Rest2 downshift time = PMW3610_REG_REST2_DOWNSHIFT
         *                        * 128 * Rest2 rate (default 100 ms)
         */
        maxtime = 255 * 128 * CONFIG_PMW3610_ALT_REST2_SAMPLE_TIME_MS;
        mintime = 128 * CONFIG_PMW3610_ALT_REST2_SAMPLE_TIME_MS;
        break;

    default:
        LOG_ERR("Not supported");
        return -ENOTSUP;
    }

    if ((time > maxtime) || (time < mintime)) {
        LOG_WRN("Downshift time %u out of range (%u - %u)", time, mintime, maxtime);
        return -EINVAL;
    }

    __ASSERT_NO_MSG((mintime > 0) && (maxtime / mintime <= UINT8_MAX));

    /* Convert time to register value */
    uint8_t value = time / mintime;

    LOG_INF("Set downshift time to %u ms (reg value 0x%x)", time, value);

    int err = pmw3610_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change downshift time");
    }

    return err;
}

static int pmw3610_set_performance(const struct device *dev, bool enabled) {
    const struct pixart_config *config = dev->config;
    int err = 0;

    if (config->force_awake) {
        uint8_t value;
        err = pmw3610_read_reg(dev, PMW3610_REG_PERFORMANCE, &value);
        if (err) {
            LOG_ERR("Can't read ref-performance %d", err);
            return err;
        }
        LOG_INF("Get performance register (reg value 0x%x)", value);

        // Set prefered RUN RATE        
        //   BIT 3:   VEL_RUNRATE    0x0: 8ms; 0x1 4ms;
        //   BIT 2:   POSHI_RUN_RATE 0x0: 8ms; 0x1 4ms;
        //   BIT 1-0: POSLO_RUN_RATE 0x0: 8ms; 0x1 4ms; 0x2 2ms; 0x4 Reserved
        uint8_t perf;
        if (config->force_awake_4ms_mode) {
            perf = 0x0d; // RUN RATE @ 4ms
        } else {
            // reset bit[3..0] to 0x0 (normal operation)
            perf = value & 0x0F; // RUN RATE @ 8ms
        }

        if (enabled) {
            perf |= 0xF0; // set bit[3..0] to 0xF (force awake)
        }
        if (perf != value) {
            err = pmw3610_write(dev, PMW3610_REG_PERFORMANCE, perf);
            if (err) {
                LOG_ERR("Can't write performance register %d", err);
                return err;
            }
            LOG_INF("Set performance register (reg value 0x%x)", perf);
        }
        LOG_INF("%s performance mode", enabled ? "enable" : "disable");
    }

    return err;
}

static int pmw3610_set_interrupt(const struct device *dev, const bool en) {
    const struct pixart_config *config = dev->config;
    int ret = gpio_pin_interrupt_configure_dt(&config->irq_gpio,
                                              en ? GPIO_INT_LEVEL_ACTIVE : GPIO_INT_DISABLE);
    if (ret < 0) {
        LOG_ERR("can't set interrupt");
    }
    return ret;
}

static int pmw3610_async_init_power_up(const struct device *dev) {
	int ret = pmw3610_write_reg(dev, PMW3610_REG_POWER_UP_RESET, PMW3610_POWERUP_CMD_RESET);
    if (ret < 0) {
        return ret;
    }
    return 0;
}

static int pmw3610_async_init_clear_ob1(const struct device *dev) {
    return pmw3610_write(dev, PMW3610_REG_OBSERVATION, 0x00);
}

static int pmw3610_async_init_check_ob1(const struct device *dev) {
    uint8_t value;
    int err = pmw3610_read_reg(dev, PMW3610_REG_OBSERVATION, &value);
    if (err) {
        LOG_ERR("Can't do self-test");
        return err;
    }

    if ((value & 0x0F) != 0x0F) {
        LOG_ERR("Failed self-test (0x%x)", value);
        return -EINVAL;
    }

    uint8_t product_id = 0x01;
    err = pmw3610_read_reg(dev, PMW3610_REG_PRODUCT_ID, &product_id);
    if (err) {
        LOG_ERR("Cannot obtain product id");
        return err;
    }

    if (product_id != PMW3610_PRODUCT_ID) {
        LOG_ERR("Incorrect product id 0x%x (expecting 0x%x)!", product_id, PMW3610_PRODUCT_ID);
        return -EIO;
    }

    return 0;
}

static int pmw3610_async_init_configure(const struct device *dev) {
    int err = 0;
    const struct pixart_config *config = dev->config;

    // clear motion registers first (required in datasheet)
    for (uint8_t reg = 0x02; (reg <= 0x05) && !err; reg++) {
        uint8_t buf[1];
        err = pmw3610_read_reg(dev, reg, buf);
    }

    if (!err) {
        err = pmw3610_set_performance(dev, true);
    }

    if (!err) {
        err = pmw3610_set_cpi(dev, config->cpi, config->swap_xy, config->inv_x, config->inv_y);
    }

    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_RUN_DOWNSHIFT,
                                         CONFIG_PMW3610_ALT_RUN_DOWNSHIFT_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST1_DOWNSHIFT,
                                         CONFIG_PMW3610_ALT_REST1_DOWNSHIFT_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST2_DOWNSHIFT,
                                         CONFIG_PMW3610_ALT_REST2_DOWNSHIFT_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST1_RATE,
                                      CONFIG_PMW3610_ALT_REST1_SAMPLE_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST2_RATE,
                                      CONFIG_PMW3610_ALT_REST2_SAMPLE_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST3_RATE,
                                      CONFIG_PMW3610_ALT_REST3_SAMPLE_TIME_MS);
    }

    if (err) {
        LOG_ERR("Config the sensor failed");
        return err;
    }

    return 0;
}

static void pmw3610_async_init(struct k_work *work) {
    struct k_work_delayable *work2 = (struct k_work_delayable *)work;
    struct pixart_data *data = CONTAINER_OF(work2, struct pixart_data, init_work);
    const struct device *dev = data->dev;

    LOG_INF("PMW3610 async init step %d", data->async_init_step);

    data->err = async_init_fn[data->async_init_step](dev);
    if (data->err) {
        if (data->init_retries < PMW3610_INIT_STEP_RETRY_COUNT) {
            data->init_retries++;
            LOG_ERR("PMW3610 initialization failed in step %d, retrying (%d/%d)",
                    data->async_init_step, data->init_retries, PMW3610_INIT_STEP_RETRY_COUNT);
            k_work_schedule(&data->init_work, K_MSEC(100));
        } else {
            LOG_ERR("PMW3610 initialization failed in step %d; restarting in %d ms",
                    data->async_init_step, CONFIG_PMW3610_ALT_INIT_RETRY_BACKOFF_MS);
            data->init_retries = 0;
            data->async_init_step = ASYNC_INIT_STEP_POWER_UP;
            k_work_schedule(&data->init_work, K_MSEC(CONFIG_PMW3610_ALT_INIT_RETRY_BACKOFF_MS));
        }
    } else {
        data->init_retries = 0;
        data->async_init_step++;

        if (data->async_init_step == ASYNC_INIT_STEP_COUNT) {
            data->ready = true; // sensor is ready to work
            LOG_INF("PMW3610 initialized");
            if (pmw3610_set_interrupt(dev, true)) {
                LOG_ERR("Failed to enable PMW3610 interrupt; restarting init");
                data->ready = false;
                data->async_init_step = ASYNC_INIT_STEP_POWER_UP;
                k_work_schedule(&data->init_work, K_MSEC(100));
            }
        } else {
            k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));
        }
    }
}

static int pmw3610_report_data(const struct device *dev) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    uint8_t buf[PMW3610_BURST_SIZE];

    if (unlikely(!data->ready)) {
        LOG_WRN("Device is not initialized yet");
        return -EBUSY;
    }

#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    int64_t now = k_uptime_get();
#endif

	int err = pmw3610_read(dev, PMW3610_REG_MOTION_BURST, buf, PMW3610_BURST_SIZE);
    if (err) {
        data->report_error_count++;
        LOG_WRN("Motion read failed (%d/%d): %d", data->report_error_count,
                PMW3610_REPORT_ERROR_RECOVERY_COUNT, err);
        if (data->report_error_count >= PMW3610_REPORT_ERROR_RECOVERY_COUNT) {
            pmw3610_begin_recovery(data);
        }
        return err;
    }
    // LOG_HEXDUMP_DBG(buf, PMW3610_BURST_SIZE, "buf");

    if (unlikely(buf[0] & PMW3610_MOTION_FAULT)) {
        LOG_WRN("Sensor fault detected");
        pmw3610_begin_recovery(data);
        return -EIO;
    }

    if (!(buf[0] & PMW3610_MOTION_MOT)) {
        /* No valid motion in this frame: never use its X/Y bytes. */
        int irq_active = gpio_pin_get_dt(&config->irq_gpio);
        if (irq_active < 0) {
            pmw3610_begin_recovery(data);
            return irq_active;
        }
        if (irq_active) {
            int64_t irq_now = k_uptime_get();
            if (data->no_motion_irq_count < UINT8_MAX) {
                data->no_motion_irq_count++;
            }
            if (data->no_motion_irq_since_ms == 0) {
                data->no_motion_irq_since_ms = irq_now;
            }
            if (data->no_motion_irq_count >= PMW3610_NO_MOTION_IRQ_RECOVERY_COUNT &&
                irq_now - data->no_motion_irq_since_ms >= CONFIG_PMW3610_ALT_STUCK_IRQ_TIME_MS) {
                LOG_ERR("Stuck PMW3610 motion IRQ");
                pmw3610_begin_recovery(data);
                return -EIO;
            }
            return -EAGAIN;
        }
        data->report_error_count = 0;
        data->no_motion_irq_count = 0;
        data->no_motion_irq_since_ms = 0;
        return 0;
    }
    data->report_error_count = 0;
    data->no_motion_irq_count = 0;
    data->no_motion_irq_since_ms = 0;

// 12-bit two's complement value to int16_t
// adapted from https://stackoverflow.com/questions/70802306/convert-a-12-bit-signed-number-in-c
#define TOINT16(val, bits) (((struct { int16_t value : bits; }){val}).value)

    int16_t x = TOINT16((buf[PMW3610_X_L_POS] + ((buf[PMW3610_XY_H_POS] & 0xF0) << 4)), 12);
    int16_t y = TOINT16((buf[PMW3610_Y_L_POS] + ((buf[PMW3610_XY_H_POS] & 0x0F) << 8)), 12);
    LOG_DBG("x/y: %d/%d", x, y);

    /*
     * A successful SPI transfer can still carry a corrupted sample. Reject
     * implausibly large single-frame deltas, and drop anything accumulated
     * before them so it cannot escape later as a jump.
     */
    if (abs(x) >= config->max_motion_delta || abs(y) >= config->max_motion_delta) {
        LOG_WRN("Extreme motion delta (x:%d, y:%d), discarded", x, y);
        data->dx = 0;
        data->dy = 0;
        pmw3610_stop_inertia(data);
        pmw3610_reset_gesture_velocity(data);
        pmw3610_reset_micro_motion(data);
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
        data->last_smp_time = now;
#endif
        return 0;
    }

    pmw3610_apply_motion_threshold(dev, &x, &y, k_uptime_get());

    pmw3610_apply_low_speed_stabilizer(dev, &x, &y);

#ifdef CONFIG_PMW3610_ALT_SMART_ALGORITHM
    int16_t shutter = ((int16_t)(buf[PMW3610_SHUTTER_H_POS] & 0x01) << 8) 
                    + buf[PMW3610_SHUTTER_L_POS];
    if (data->sw_smart_flag && shutter < 45) {
        pmw3610_write(dev, 0x32, 0x00);
        data->sw_smart_flag = false;
    }
    if (!data->sw_smart_flag && shutter > 45) {
        pmw3610_write(dev, 0x32, 0x80);
        data->sw_smart_flag = true;
    }
#endif

#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    // purge accumulated delta, if last sampled had not been reported on last report tick
    if (now - data->last_smp_time >= CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN) {
        data->dx = 0;
        data->dy = 0;
    }
    data->last_smp_time = now;
#endif

    // accumulate delta until report in next iteration
    data->dx += x;
    data->dy += y;

#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    // strict to report inerval
    if (now - data->last_rpt_time < CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN) {
        return 0;
    }
#endif

    // fetch report value; excess beyond max-report-delta is discarded, not deferred
    int16_t rx = (int16_t)CLAMP(data->dx, -(int64_t)config->max_report_delta,
                                (int64_t)config->max_report_delta);
    int16_t ry = (int16_t)CLAMP(data->dy, -(int64_t)config->max_report_delta,
                                (int64_t)config->max_report_delta);

    if (pmw3610_vertical_scroll_direction_is_inverted(dev)) {
        if (config->vertical_scroll_uses_x_axis) {
            rx = (rx == INT16_MIN) ? INT16_MAX : -rx;
        } else {
            ry = (ry == INT16_MIN) ? INT16_MAX : -ry;
        }
    }
    if (pmw3610_horizontal_scroll_direction_is_inverted(dev)) {
        if (config->vertical_scroll_uses_x_axis) {
            ry = (ry == INT16_MIN) ? INT16_MAX : -ry;
        } else {
            rx = (rx == INT16_MIN) ? INT16_MAX : -rx;
        }
    }

    bool have_x = rx != 0;
    bool have_y = ry != 0;

    if (have_x || have_y) {
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
        data->last_rpt_time = now;
#else
        int64_t now = k_uptime_get();
#endif
        bool inertia_active = pmw3610_inertial_scroll_is_enabled(dev);
        if (inertia_active) {
            pmw3610_stop_inertia(data);
        }

        data->dx = 0;
        data->dy = 0;
        if (have_x) {
            input_report(dev, config->evt_type, config->x_input_code, rx, !have_y, K_NO_WAIT);
        }
        if (have_y) {
            input_report(dev, config->evt_type, config->y_input_code, ry, true, K_NO_WAIT);
        }

        if (inertia_active && pmw3610_inertial_scroll_is_enabled(dev)) {
            pmw3610_update_inertia_from_motion(data, config, rx, ry, now);
        }
    }

    return err;
}

static void pmw3610_gpio_callback(const struct device *gpiob, struct gpio_callback *cb,
                                  uint32_t pins) {
    struct pixart_data *data = CONTAINER_OF(cb, struct pixart_data, irq_gpio_cb);
    const struct device *dev = data->dev;
    pmw3610_set_interrupt(dev, false);
    k_work_reschedule(&data->trigger_work, K_NO_WAIT);
}

static void pmw3610_work_callback(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct pixart_data *data = CONTAINER_OF(dwork, struct pixart_data, trigger_work);
    const struct device *dev = data->dev;
    int err = pmw3610_report_data(dev);

    /*
     * After a recovery has started, data->ready is false and the IRQ must stay
     * off until init finishes; re-enabling a level IRQ here would loop.
     */
    if (!data->ready) {
        return;
    }

    if (err == -EAGAIN) {
        /* IRQ asserted without MOT: re-check shortly instead of spinning. */
        k_work_reschedule(&data->trigger_work, K_MSEC(PMW3610_IRQ_RECHECK_DELAY_MS));
        return;
    }

    if (pmw3610_set_interrupt(dev, true)) {
        pmw3610_begin_recovery(data);
    }
}

static int pmw3610_init_irq(const struct device *dev) {
    int err;
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;

    // check readiness of irq gpio pin
    if (!device_is_ready(config->irq_gpio.port)) {
        LOG_ERR("IRQ GPIO device not ready");
        return -ENODEV;
    }

    // init the irq pin
    err = gpio_pin_configure_dt(&config->irq_gpio, GPIO_INPUT);
    if (err) {
        LOG_ERR("Cannot configure IRQ GPIO");
        return err;
    }

    // setup and add the irq callback associated
    gpio_init_callback(&data->irq_gpio_cb, pmw3610_gpio_callback, BIT(config->irq_gpio.pin));

    err = gpio_add_callback(config->irq_gpio.port, &data->irq_gpio_cb);
    if (err) {
        LOG_ERR("Cannot add IRQ GPIO callback");
    }

    return err;
}

static int pmw3610_init(const struct device *dev) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    int err;

	if (!spi_is_ready_dt(&config->spi)) {
		LOG_ERR("%s is not ready", config->spi.bus->name);
		return -ENODEV;
	}

    // init device pointer
    data->dev = dev;
    data->dx = 0;
    data->dy = 0;
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    data->last_smp_time = 0;
    data->last_rpt_time = 0;
#endif

    // init smart algorithm flag;
    data->sw_smart_flag = false;

    // init trigger handler work
    k_mutex_init(&data->spi_mutex);
    k_work_init_delayable(&data->trigger_work, pmw3610_work_callback);
    k_work_init_delayable(&data->inertia_work, pmw3610_inertia_work_callback);

    // init irq routine
    err = pmw3610_init_irq(dev);
    if (err) {
        return err;
    }

    // Setup delayable and non-blocking init jobs, including following steps:
    // 1. power reset
    // 2. upload initial settings
    // 3. other configs like cpi, downshift time, sample time etc.
    // The sensor is ready to work (i.e., data->ready=true after the above steps are finished)
    k_work_init_delayable(&data->init_work, pmw3610_async_init);

    k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));

    return err;
}

static int pmw3610_alt_attr_set(const struct device *dev, enum sensor_channel chan,
                            enum sensor_attribute attr, const struct sensor_value *val) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    int err;

    if (unlikely(chan != SENSOR_CHAN_ALL)) {
        return -ENOTSUP;
    }

    if (unlikely(!data->ready)) {
        LOG_DBG("Device is not initialized yet");
        return -EBUSY;
    }

    switch ((uint32_t)attr) {
    case PMW3610_ALT_ATTR_CPI:
        err = pmw3610_set_cpi(dev, PMW3610_SVALUE_TO_CPI(*val),
                              config->swap_xy, config->inv_x, config->inv_y);
        break;

    case PMW3610_ALT_ATTR_RUN_DOWNSHIFT_TIME:
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_RUN_DOWNSHIFT, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST1_DOWNSHIFT_TIME:
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST1_DOWNSHIFT, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST2_DOWNSHIFT_TIME:
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST2_DOWNSHIFT, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST1_SAMPLE_TIME:
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST1_RATE, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST2_SAMPLE_TIME:
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST2_RATE, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST3_SAMPLE_TIME:
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST3_RATE, PMW3610_SVALUE_TO_TIME(*val));
        break;

    default:
        LOG_ERR("Unknown attribute");
        err = -ENOTSUP;
    }

    return err;
}

static const struct sensor_driver_api pmw3610_driver_api = {
    .attr_set = pmw3610_alt_attr_set,
};

// #if IS_ENABLED(CONFIG_PM_DEVICE)
// static int pmw3610_pm_action(const struct device *dev, enum pm_device_action action) {
//     switch (action) {
//     case PM_DEVICE_ACTION_SUSPEND:
//         return pmw3610_set_interrupt(dev, false);
//     case PM_DEVICE_ACTION_RESUME:
//         return pmw3610_set_interrupt(dev, true);
//     default:
//         return -ENOTSUP;
//     }
// }
// #endif // IS_ENABLED(CONFIG_PM_DEVICE)
// PM_DEVICE_DT_INST_DEFINE(n, pmw3610_pm_action);

#define PMW3610_SPI_MODE (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_MODE_CPOL | \
                        SPI_MODE_CPHA | SPI_TRANSFER_MSB)

#define PMW3610_DECLARE_INERTIAL_LAYERS(n)                                     \
  COND_CODE_1(DT_NODE_HAS_PROP(DT_DRV_INST(n), inertial_scroll_layers),        \
              (static const uint8_t inertial_scroll_layers_##n[] =             \
                   DT_PROP(DT_DRV_INST(n), inertial_scroll_layers);),          \
              ())

#define PMW3610_INIT_INERTIAL_LAYERS(n)                                        \
  COND_CODE_1(DT_NODE_HAS_PROP(DT_DRV_INST(n), inertial_scroll_layers),        \
              (.inertial_scroll_layers = inertial_scroll_layers_##n,           \
               .inertial_scroll_layer_count =                                  \
                   ARRAY_SIZE(inertial_scroll_layers_##n),),                   \
              (.inertial_scroll_layers = NULL,                                 \
               .inertial_scroll_layer_count = 0,))

#define PMW3610_DEFINE(n)                                                      \
    PMW3610_DECLARE_INERTIAL_LAYERS(n)                                         \
    static struct pixart_data data##n;                                         \
    static const struct pixart_config config##n = {                            \
		.spi = SPI_DT_SPEC_INST_GET(n, PMW3610_SPI_MODE, T_CS_HOLD_DELAY_US),		                   \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                       \
        .cpi = DT_PROP(DT_DRV_INST(n), cpi),                                   \
        .swap_xy = DT_PROP(DT_DRV_INST(n), swap_xy),                           \
        .inv_x = DT_PROP(DT_DRV_INST(n), invert_x),                            \
        .inv_y = DT_PROP(DT_DRV_INST(n), invert_y),                            \
        .evt_type = DT_PROP(DT_DRV_INST(n), evt_type),                         \
        .x_input_code = DT_PROP(DT_DRV_INST(n), x_input_code),                 \
        .y_input_code = DT_PROP(DT_DRV_INST(n), y_input_code),                 \
        .force_awake = DT_PROP(DT_DRV_INST(n), force_awake),                   \
        .force_awake_4ms_mode = DT_PROP(DT_DRV_INST(n), force_awake_4ms_mode), \
        .motion_threshold = DT_PROP(DT_DRV_INST(n), motion_threshold),         \
        .motion_threshold_timeout_ms =                                         \
            DT_PROP(DT_DRV_INST(n), motion_threshold_timeout_ms),              \
        .max_motion_delta = DT_PROP(DT_DRV_INST(n), max_motion_delta),         \
        .max_report_delta = DT_PROP(DT_DRV_INST(n), max_report_delta),         \
        .low_speed_stabilizer = DT_PROP(DT_DRV_INST(n), low_speed_stabilizer), \
        .low_speed_stabilizer_threshold =                                      \
            DT_PROP(DT_DRV_INST(n), low_speed_stabilizer_threshold),           \
        .low_speed_stabilizer_timeout_ms =                                     \
            DT_PROP(DT_DRV_INST(n), low_speed_stabilizer_timeout_ms),          \
        .inertial_scroll = DT_PROP(DT_DRV_INST(n), inertial_scroll),           \
        .scroll_direction_toggle =                                             \
            DT_PROP(DT_DRV_INST(n), scroll_direction_toggle),                  \
        .inertial_scroll_decay_pct =                                            \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_decay_pct, 99),         \
        .inertial_scroll_decay_basis_points =                                  \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_decay_basis_points, 0), \
        .inertial_scroll_interval_ms =                                         \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_interval_ms, 10),       \
        .inertial_scroll_threshold =                                           \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_threshold, 4),          \
        .inertial_scroll_gain_pct =                                            \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_gain_pct, 130),         \
        .inertial_scroll_max_velocity =                                        \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_max_velocity, 32),      \
        .inertial_scroll_max_duration_ms =                                     \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_max_duration_ms, 1800), \
        .inertial_scroll_fade_duration_ms =                                    \
            DT_PROP_OR(DT_DRV_INST(n), inertial_scroll_fade_duration_ms, 250), \
        .vertical_scroll_uses_x_axis =                                         \
            DT_PROP(DT_DRV_INST(n), vertical_scroll_uses_x_axis),               \
        PMW3610_INIT_INERTIAL_LAYERS(n)                                        \
    };                                                                         \
    DEVICE_DT_INST_DEFINE(n, pmw3610_init, NULL, &data##n, &config##n, POST_KERNEL, \
                          CONFIG_INPUT_PMW3610_INIT_PRIORITY, &pmw3610_driver_api);


DT_INST_FOREACH_STATUS_OKAY(PMW3610_DEFINE)


#define GET_PMW3610_DEV(node_id) DEVICE_DT_GET(node_id),

static const struct device *pmw3610_devs[] = {
    DT_FOREACH_STATUS_OKAY(pixart_pmw3610_alt, GET_PMW3610_DEV)
};


#define PMW3610_DEVICE_COUNT ARRAY_SIZE(pmw3610_devs)

void pmw3610_toggle_inertial_scroll_all(void) {
  for (size_t i = 0; i < PMW3610_DEVICE_COUNT; i++) {
    const struct device *dev = pmw3610_devs[i];
    struct pixart_data *data = dev->data;
    if (pmw3610_supports_inertia(dev)) {
      pmw3610_stop_inertia(data);
      pmw3610_reset_gesture_velocity(data);
    }
  }
}

void pmw3610_toggle_vertical_scroll_direction_all(void) {
  for (size_t i = 0; i < PMW3610_DEVICE_COUNT; i++) {
    const struct device *dev = pmw3610_devs[i];
    struct pixart_data *data = dev->data;
    if (pmw3610_supports_inertia(dev)) {
      pmw3610_stop_inertia(data);
      pmw3610_reset_gesture_velocity(data);
    }
  }
}

void pmw3610_toggle_horizontal_scroll_direction_all(void) {
  for (size_t i = 0; i < PMW3610_DEVICE_COUNT; i++) {
    const struct device *dev = pmw3610_devs[i];
    struct pixart_data *data = dev->data;
    if (pmw3610_supports_inertia(dev)) {
      pmw3610_stop_inertia(data);
      pmw3610_reset_gesture_velocity(data);
    }
  }
}

void pmw3610_invert_scroll_all(bool invert) {
  ARG_UNUSED(invert);
  pmw3610_toggle_vertical_scroll_direction_all();
}

void pmw3610_invert_horizontal_scroll_all(bool invert) {
  ARG_UNUSED(invert);
  pmw3610_toggle_horizontal_scroll_direction_all();
}

void pmw3610_set_vertical_scroll_direction_all(bool inverted) {
  ARG_UNUSED(inverted);
  pmw3610_toggle_vertical_scroll_direction_all();
}

void pmw3610_set_horizontal_scroll_direction_all(bool inverted) {
  ARG_UNUSED(inverted);
  pmw3610_toggle_horizontal_scroll_direction_all();
}

void pmw3610_set_inertial_scroll_all(bool enabled) {
  ARG_UNUSED(enabled);
  pmw3610_toggle_inertial_scroll_all();
}

static int on_activity_state(const zmk_event_t *eh) {
    struct zmk_activity_state_changed *state_ev = as_zmk_activity_state_changed(eh);

    if (!state_ev) {
        LOG_WRN("NO EVENT, leaving early");
        return 0;
    }

    bool enable = state_ev->state == ZMK_ACTIVITY_ACTIVE ? 1 : 0;
    for (size_t i = 0; i < ARRAY_SIZE(pmw3610_devs); i++) {
        pmw3610_set_performance(pmw3610_devs[i], enable);
    }

    return 0;
}

ZMK_LISTENER(zmk_pmw3610_idle_sleeper, on_activity_state);
ZMK_SUBSCRIPTION(zmk_pmw3610_idle_sleeper, zmk_activity_state_changed);

#if !IS_ENABLED(CONFIG_ZMK_SPLIT) || IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
static int on_layer_state(const zmk_event_t *eh) {
    struct zmk_layer_state_changed *ev = as_zmk_layer_state_changed(eh);
    if (!ev) {
        return 0;
    }
    for (size_t i = 0; i < PMW3610_DEVICE_COUNT; i++) {
        const struct device *dev = pmw3610_devs[i];
        if (!pmw3610_inertial_scroll_is_enabled(dev)) {
            struct pixart_data *data = dev->data;
            pmw3610_stop_inertia(data);
            pmw3610_reset_gesture_velocity(data);
        }
    }
    return 0;
}

ZMK_LISTENER(zmk_pmw3610_layer_listener, on_layer_state);
ZMK_SUBSCRIPTION(zmk_pmw3610_layer_listener, zmk_layer_state_changed);
#endif
