/*
- Copyright (c) 2023 Sviatoslav Bulbakha
 *
- SPDX-License-Identifier: MIT
 */

#include "debounce.h"
#include "kscan_gpio.h"

#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/kscan.h>
#include <zephyr/logging/log.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define WAIT_DISCHARGE()
#define WAIT_CHARGE()

#define DT_DRV_COMPAT zmk_kscan_gpio_ec

#define INST_ROWS_LEN(n) DT_INST_PROP_LEN(n, row_gpios)
#define INST_MUX_SELS_LEN(n) DT_INST_PROP_LEN(n, mux_sel_gpios)
#define INST_COL_CHANNELS_LEN(n) DT_INST_PROP_LEN(n, col_channels)

#define KSCAN_GPIO_ROW_CFG_INIT(idx, inst_idx)                                 \
  KSCAN_GPIO_GET_BY_IDX(DT_DRV_INST(inst_idx), row_gpios, idx)
#define KSCAN_GPIO_MUX_SEL_CFG_INIT(idx, inst_idx)                             \
  KSCAN_GPIO_GET_BY_IDX(DT_DRV_INST(inst_idx), mux_sel_gpios, idx)

#define INST_MATRIX_LEN(n) (INST_ROWS_LEN(n) * INST_COL_CHANNELS_LEN(n))

// clang-format off
#if IS_ENABLED(CONFIG_SHIELD_TAKO_LEFT)

/* LEFT HAND */
const uint16_t actuation_threshold[] = {
    650, 650, 650, 650, 650, 650,
    650, 650, 650, 650, 650, 650,
    650, 650, 650, 650, 650, 650,
    650, 650, 650, 650, 650, 650,
};

const uint16_t release_threshold[] = {
    600, 600, 600, 600, 600, 600,
    600, 600, 600, 600, 600, 600,
    600, 600, 600, 600, 600, 600,
    600, 600, 600, 600, 600, 600,
};
#else

/* RIGHT HAND */
const uint16_t actuation_threshold[] = {
    650, 650, 650, 650, 650,
    650, 650, 650, 650, 650,
    650, 650, 650, 650, 650,
    650, 650, 650, 650, 650,
};

const uint16_t release_threshold[] = {
    600, 600, 600, 600, 600,
    600, 600, 600, 600, 600,
    600, 600, 600, 600, 600,
    600, 600, 600, 600, 600,
};
#endif
// clang-format on

struct kscan_ec_data {
  const struct device *dev;
  struct adc_sequence adc_seq;
  int16_t adc_raw;

  struct k_work work;
  struct k_timer work_timer;
  kscan_callback_t callback;
  bool *matrix_state;
};

struct kscan_ec_config {
  struct kscan_gpio_list direct;
  struct kscan_gpio_list mux_sels;
  struct kscan_gpio power;
  struct kscan_gpio mux_en;
  struct kscan_gpio discharge;
  struct adc_dt_spec adc_channel;

  size_t rows;
  size_t cols;

  int32_t poll_period_ms;
  int32_t idle_poll_period_ms;
  int32_t sleep_poll_period_ms;

  int32_t col_channels[];
};

/**
- Get the index of a matrix state array from a row and column.
 */
static int state_index_rc(const struct kscan_ec_config *config, const int row,
                          const int col) {
  __ASSERT(row < config->rows, "Invalid row %i", row);
  __ASSERT(col < config->cols, "Invalid col %i", row);

  return (row * config->cols) + col;
}

static int kscan_ec_configure(const struct device *dev,
                              const kscan_callback_t callback) {
  LOG_DBG("KSCAN EC configure");

  struct kscan_ec_data *data = dev->data;

  if (!callback) {
    return -EINVAL;
  }

  data->callback = callback;

  return 0;
}

static int kscan_ec_enable(const struct device *dev) {
  LOG_DBG("KSCAN EC enable");

  struct kscan_ec_data *data = dev->data;
  const struct kscan_ec_config *config = dev->config;

  k_timer_start(&data->work_timer, K_MSEC(config->poll_period_ms),
                K_MSEC(config->poll_period_ms));

  return 0;
}

static int kscan_ec_disable(const struct device *dev) {
  LOG_DBG("KSCAN EC disable");

  struct kscan_ec_data *data = dev->data;
  k_timer_stop(&data->work_timer);

  return 0;
}

static void kscan_ec_timer_handler(struct k_timer *timer) {
  struct kscan_ec_data *data =
      CONTAINER_OF(timer, struct kscan_ec_data, work_timer);
  k_work_submit(&data->work);
}

static void kscan_ec_work_handler(struct k_work *work) {
  struct kscan_ec_data *data = CONTAINER_OF(work, struct kscan_ec_data, work);
  const struct kscan_ec_config *config = data->dev->config;
  struct adc_sequence *adc_seq = &data->adc_seq;

  int rc;

  int16_t matrix_read[config->rows * config->cols];

  /* Power on */
  gpio_pin_set_dt(&config->power.spec, 1);

  /* Wait for everything to power on. */
  k_sleep(K_MSEC(2));

  for (int col = 0; col < config->cols; col++) {
    uint8_t ch = config->col_channels[col];

    // Select mux
    gpio_pin_set_dt(&config->mux_en.spec, 1);
    gpio_pin_set_dt(&config->mux_sels.gpios[0].spec, ch & 1);
    gpio_pin_set_dt(&config->mux_sels.gpios[1].spec, ch & 2);
    gpio_pin_set_dt(&config->mux_sels.gpios[2].spec, ch & 4);
    gpio_pin_set_dt(&config->mux_en.spec, 0);

    for (int row = 0; row < config->rows; row++) {
      const int index = state_index_rc(config, row, col);

      gpio_pin_set_dt(&config->direct.gpios[row].spec, 0);

      // --- LOCK ---
      const unsigned int lock = irq_lock();
      gpio_pin_configure_dt(&config->discharge.spec, GPIO_INPUT);
      gpio_pin_set_dt(&config->direct.gpios[row].spec, 1);

      WAIT_CHARGE();

      rc = adc_read(config->adc_channel.dev, adc_seq);
      adc_seq->calibrate = false;

      if (rc == 0) {
        matrix_read[index] = data->adc_raw;
      } else {
        LOG_ERR("Failed to read ADC: %d", rc);
        matrix_read[index] = -1;
      }
      irq_unlock(lock);
      // -- END LOCK --

      gpio_pin_set_dt(&config->discharge.spec, 0);
      gpio_pin_configure_dt(&config->discharge.spec, GPIO_OUTPUT);
      WAIT_DISCHARGE();
    }
  }

  /* Power off */
  gpio_pin_set_dt(&config->power.spec, 0);
  gpio_pin_set_dt(&config->mux_en.spec, 0);

  for (int i = 0; i < config->direct.len; i++) {
    gpio_pin_set_dt(&config->direct.gpios
