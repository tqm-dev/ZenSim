/*
 * SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 Takuma Hayashi
 *
 * This file is part of ZenSim.
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
 * General Public License as published by the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
 * implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
 * License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License along with this program. If not, see
 * <https://www.gnu.org/licenses/>.
 */

/*
 * Pinball: each flipper is up while its button is held down, and each hit on a bumper scores and lights the
 * score lamp. Only the GPIO and PWM driver APIs: on real hardware the same code reads real buttons and sensors
 * and drives real servos and a real lamp, with a gpios and a pwms property of real controllers.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(pinball, LOG_LEVEL_INF);

/* Bold black on yellow: the score stands out among the lines of the drivers */
#define HIGHLIGHT "\x1b[1;30;43m"
#define NORMAL    "\x1b[0m"

struct flipper {
	const char *name;
	struct gpio_dt_spec button;
	struct pwm_dt_spec servo;
	/* Pulse widths (ns) */
	uint32_t rest;
	uint32_t strike;
	struct gpio_callback cb;
	struct k_work work;
};

#define SERVO(node)     DT_PHANDLE(node, servo)
#define MAX_ANGLE(node) (DT_PROP(SERVO(node), max_angle) * 10)
#define PULSE(node, decidegrees)                                                                   \
	(DT_PROP(SERVO(node), min_pulse_ns) +                                                      \
	 (uint32_t)((int64_t)(DT_PROP(SERVO(node), max_pulse_ns) -                                 \
			      DT_PROP(SERVO(node), min_pulse_ns)) *                                \
		    DT_PROP(node, decidegrees) / MAX_ANGLE(node)))

#define FLIPPER_CHECK(node)                                                                        \
	BUILD_ASSERT((DT_PROP(node, rest_decidegrees) <= MAX_ANGLE(node)) &&                       \
			     (DT_PROP(node, strike_decidegrees) <= MAX_ANGLE(node)),               \
		     DT_NODE_FULL_NAME(node) ": servo angles out of range");

#define FLIPPER(node)                                                                              \
	{                                                                                          \
		.name = DT_NODE_FULL_NAME(node),                                                   \
		.button = GPIO_DT_SPEC_GET(DT_PHANDLE(node, button), gpios),                       \
		.servo = PWM_DT_SPEC_GET(SERVO(node)),                                             \
		.rest = PULSE(node, rest_decidegrees),                                             \
		.strike = PULSE(node, strike_decidegrees),                                         \
	},

DT_FOREACH_STATUS_OKAY(zen_flipper, FLIPPER_CHECK)

static struct flipper flippers[] = {DT_FOREACH_STATUS_OKAY(zen_flipper, FLIPPER)};

/* The servo to where the button's level now says: a bouncing button ends at the right one */
static void follow_button(struct k_work *work)
{
	struct flipper *f = CONTAINER_OF(work, struct flipper, work);
	int down = gpio_pin_get_dt(&f->button);
	int err = (down < 0) ? down : pwm_set_pulse_dt(&f->servo, down ? f->strike : f->rest);

	if (err != 0) {
		LOG_ERR("%s: %d", f->name, err);
	} else {
		LOG_INF("%s %s", f->name, down ? "up" : "down");
	}
}

/* Interrupt context: the PWM driver may have to wait */
static void on_button(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	k_work_submit(&CONTAINER_OF(cb, struct flipper, cb)->work);
}

static int flipper_init(struct flipper *f)
{
	int err;

	if (!pwm_is_ready_dt(&f->servo) || !gpio_is_ready_dt(&f->button)) {
		return -ENODEV;
	}

	k_work_init(&f->work, follow_button);
	gpio_init_callback(&f->cb, on_button, BIT(f->button.pin));

	err = gpio_pin_configure_dt(&f->button, GPIO_INPUT);
	if (err == 0) {
		err = gpio_add_callback_dt(&f->button, &f->cb);
	}
	if (err == 0) {
		err = gpio_pin_interrupt_configure_dt(&f->button, GPIO_INT_EDGE_BOTH);
	}
	if (err == 0) {
		/* Where the button is at the start */
		k_work_submit(&f->work);
	}
	return err;
}

struct score_lamp {
	const char *name;
	struct gpio_dt_spec output;
	k_timeout_t on;
	struct k_work_delayable off;
};

#define SCORE_LAMP(node)                                                                           \
	{                                                                                          \
		.name = DT_NODE_FULL_NAME(node),                                                   \
		.output = GPIO_DT_SPEC_GET(DT_PHANDLE(node, lamp), gpios),                         \
		.on = K_MSEC(DT_PROP(node, on_ms)),                                                \
	},

static struct score_lamp score_lamps[] = {DT_FOREACH_STATUS_OKAY(zen_score_lamp, SCORE_LAMP)};

static void set_lamp(struct score_lamp *l, int on)
{
	int err = gpio_pin_set_dt(&l->output, on);

	if (err != 0) {
		LOG_ERR("%s: %d", l->name, err);
	}
}

static void lamp_off(struct k_work *work)
{
	struct k_work_delayable *off = k_work_delayable_from_work(work);

	set_lamp(CONTAINER_OF(off, struct score_lamp, off), 0);
}

static int score_lamp_init(struct score_lamp *l)
{
	if (!gpio_is_ready_dt(&l->output)) {
		return -ENODEV;
	}

	k_work_init_delayable(&l->off, lamp_off);
	return gpio_pin_configure_dt(&l->output, GPIO_OUTPUT_INACTIVE);
}

struct bumper {
	const char *name;
	struct gpio_dt_spec sensor;
	uint32_t points;
	/* Hits not in the score yet */
	atomic_t hits;
	struct gpio_callback cb;
	struct k_work work;
};

#define BUMPER(node)                                                                               \
	{                                                                                          \
		.name = DT_NODE_FULL_NAME(node),                                                   \
		.sensor = GPIO_DT_SPEC_GET(DT_PHANDLE(node, sensor), gpios),                       \
		.points = DT_PROP(node, points),                                                   \
	},

static struct bumper bumpers[] = {DT_FOREACH_STATUS_OKAY(zen_bumper, BUMPER)};

/* Only the system work queue touches it */
static uint32_t score;

static void add_score(struct k_work *work)
{
	struct bumper *b = CONTAINER_OF(work, struct bumper, work);
	uint32_t points = (uint32_t)atomic_clear(&b->hits) * b->points;

	if (points != 0) {
		score += points;
		LOG_INF(HIGHLIGHT " ★★★ SCORE %u ★★★  %s +%u " NORMAL, score, b->name, points);
		ARRAY_FOR_EACH_PTR(score_lamps, l) {
			set_lamp(l, 1);
			/* More points while it is lit: it stays lit longer */
			k_work_reschedule(&l->off, l->on);
		}
	}
}

/* Interrupt context. Counted here: two hits may come before the work runs */
static void on_hit(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	struct bumper *b = CONTAINER_OF(cb, struct bumper, cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	atomic_inc(&b->hits);
	k_work_submit(&b->work);
}

static int bumper_init(struct bumper *b)
{
	int err;

	if (!gpio_is_ready_dt(&b->sensor)) {
		return -ENODEV;
	}

	k_work_init(&b->work, add_score);
	gpio_init_callback(&b->cb, on_hit, BIT(b->sensor.pin));

	err = gpio_pin_configure_dt(&b->sensor, GPIO_INPUT);
	if (err == 0) {
		err = gpio_add_callback_dt(&b->sensor, &b->cb);
	}
	if (err == 0) {
		err = gpio_pin_interrupt_configure_dt(&b->sensor, GPIO_INT_EDGE_TO_ACTIVE);
	}
	return err;
}

int main(void)
{
	ARRAY_FOR_EACH_PTR(flippers, f) {
		int err = flipper_init(f);

		if (err != 0) {
			LOG_ERR("%s: cannot set up: %d", f->name, err);
			return err;
		}
	}

	/* Before the bumpers, which light them */
	ARRAY_FOR_EACH_PTR(score_lamps, l) {
		int err = score_lamp_init(l);

		if (err != 0) {
			LOG_ERR("%s: cannot set up: %d", l->name, err);
			return err;
		}
	}

	ARRAY_FOR_EACH_PTR(bumpers, b) {
		int err = bumper_init(b);

		if (err != 0) {
			LOG_ERR("%s: cannot set up: %d", b->name, err);
			return err;
		}
	}

	return 0;
}
