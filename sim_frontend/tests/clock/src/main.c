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
 * Prints k_uptime_get() every 100 ms, and checks that k_sleep(), k_timer and a timeout of
 * k_sem_take() end when they should. "FAIL" when not (run.sh looks for it).
 */

#include <zephyr/kernel.h>

#define PERIOD_MS 50

static K_SEM_DEFINE(never, 0, 1);
static atomic_t expired;

static void on_timer(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	atomic_inc(&expired);
}
static K_TIMER_DEFINE(periodic, on_timer, NULL);

/* A timeout may end up to one tick late, never early */
static void check(const char *what, int64_t start, uint32_t ms)
{
	int64_t late = k_uptime_ticks() - start - k_ms_to_ticks_ceil64(ms);

	printk("%s %s %u ms: %lld ticks late\n", (late >= 0 && late <= 1) ? "ok" : "FAIL", what, ms, late);
}

static void timeouts(void)
{
	static const uint32_t ms[] = {1, 2, 7, 100, 1500};

	for (;;) {
		ARRAY_FOR_EACH(ms, i) {
			int64_t start = k_uptime_ticks();

			k_sleep(K_MSEC(ms[i]));
			check("k_sleep", start, ms[i]);

			start = k_uptime_ticks();
			(void)k_sem_take(&never, K_MSEC(ms[i]));
			check("k_sem_take", start, ms[i]);
		}
	}
}
K_THREAD_DEFINE(timeouts_thread, 1024, timeouts, NULL, NULL, NULL, 5, 0, 0);

int main(void)
{
	int64_t start = k_uptime_get();

	printk("ticks per second %d\n", CONFIG_SYS_CLOCK_TICKS_PER_SEC);
	k_timer_start(&periodic, K_MSEC(PERIOD_MS), K_MSEC(PERIOD_MS));
	for (int64_t next = 100;; next += 100) {
		k_sleep(K_TIMEOUT_ABS_MS(next));

		/* The timer's last one may be due at this very moment */
		int64_t due = (k_uptime_get() - start) / PERIOD_MS;
		int64_t count = atomic_get(&expired);

		printk("uptime %lld\n", k_uptime_get());
		if (count < due - 1 || count > due) {
			printk("FAIL k_timer: %lld times, not %lld\n", count, due);
		}
	}
	return 0;
}
