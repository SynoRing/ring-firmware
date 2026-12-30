#include "brownout_trace.h"
#include "pmic.h"
#include "battery_monitor.h"
#include "devlog.h"
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <stdio.h>
#include <errno.h>

#define REG_STAT0	0x00
#define REG_STAT1	0x01
#define STAT0_VIN	0x01

#define POLL_MS		20	/* VIN edge detector period while alive */
#define BURST_MS	5	/* sample period after VIN loss */
#define BURST_TOTAL_MS	3000	/* give up (or the rail gives up first) */

static void flush(char *text, int *n, unsigned *count)
{
	if (*count) {
		(void)devlog("%s", text);
	}
	*n = 0;
	*count = 0;
}

static void burst(void)
{
	int64_t t0 = k_uptime_get();
	char text[64];
	int n = 0;
	unsigned count = 0;

	printk("[brownout] VIN lost, tracing\n");
	while (k_uptime_get() - t0 < BURST_TOTAL_MS) {
		uint8_t st0 = 0xFF, st1 = 0xFF;
		int mv = battery_monitor_sample_mv();
		(void)pmic_read_reg(REG_STAT0, &st0);
		(void)pmic_read_reg(REG_STAT1, &st1);
		n += snprintf(text + n, sizeof(text) - n, "%s+%u:%d/%02x/%02x",
			      count ? " " : "bo ", (unsigned)(k_uptime_get() - t0),
			      mv, st0, st1);
		if (++count == 3 || n > 44) {
			flush(text, &n, &count);
		}
		if (st0 != 0xFF && (st0 & STAT0_VIN)) {
			break;	/* charger is back; nothing more to learn */
		}
		k_msleep(BURST_MS);
	}
	flush(text, &n, &count);
	(void)devlog("bo end");
}

/* ---- PMID-from-BAT load test (charger stays plugged in) ---- */
#define REG_ICCTRL1	0x36
#define PMID_MODE_MASK	0x03
#define PMID_MODE_BAT	0x01	/* PMID powered from BAT only, even with VIN */
#define PT_ABORT_MV	2800	/* 3V0 normally sits at 2990 +-5 */

static K_SEM_DEFINE(test_sem, 0, 1);
static uint32_t test_ms = 2000;

int brownout_pmid_test_request(uint32_t duration_ms)
{
	if (duration_ms < 100 || duration_ms > 60000) return -EINVAL;
	test_ms = duration_ms;
	k_sem_give(&test_sem);
	return 0;
}

static void pmid_test(void)
{
	uint8_t st0 = 0, ctrl1 = 0;

	if (pmic_read_reg(REG_STAT0, &st0) || !(st0 & STAT0_VIN)) {
		(void)devlog("pt abort: VIN not present");
		return;
	}
	if (pmic_read_reg(REG_ICCTRL1, &ctrl1)) {
		(void)devlog("pt abort: ICCTRL1 read failed");
		return;
	}
	int before = battery_monitor_sample_mv();
	(void)devlog("pt start %ums ICCTRL1=%02x vdd=%d", (unsigned)test_ms, ctrl1, before);

	int64_t t0 = k_uptime_get();
	if (pmic_write_reg(REG_ICCTRL1, (ctrl1 & ~PMID_MODE_MASK) | PMID_MODE_BAT)) {
		(void)devlog("pt abort: ICCTRL1 write failed");
		return;
	}
	int min_mv = 9999;
	int64_t last_log = 0;
	unsigned samples = 0;
	const char *reason = "ok";
	while (k_uptime_get() - t0 < test_ms) {
		int mv = battery_monitor_sample_mv();
		samples++;
		if (mv > 0 && mv < min_mv) {
			min_mv = mv;
		}
		if (mv > 0 && mv < PT_ABORT_MV) {
			reason = "sag";
			break;	/* restore before the rail collapses */
		}
		int64_t el = k_uptime_get() - t0;
		if (el - last_log >= 250) {
			last_log = el;
			(void)devlog("pt +%u:%d min=%d", (unsigned)el, mv, min_mv);
		}
		k_usleep(500);
	}
	int64_t el = k_uptime_get() - t0;
	int rc = pmic_write_reg(REG_ICCTRL1, ctrl1);
	int after = battery_monitor_sample_mv();
	(void)devlog("pt end %s t=%u min=%d n=%u restore=%d vdd=%d",
		     reason, (unsigned)el, min_mv, samples, rc, after);
	printk("[brownout] pmid test %s t=%u min=%d restore=%d\n",
	       reason, (unsigned)el, min_mv, rc);
}

static void trace_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	k_msleep(4000);	/* let pmic_init / BLE init finish first */
	bool vin = false, known = false;

	for (;;) {
		uint8_t s0;
		if (pmic_read_reg(REG_STAT0, &s0) == 0) {
			bool now = (s0 & STAT0_VIN) != 0;
			if (known && vin && !now) {
				burst();
				known = false;	/* re-arm from a fresh reading */
			} else {
				vin = now;
				known = true;
			}
		}
		if (k_sem_take(&test_sem, K_MSEC(POLL_MS)) == 0) {
			pmid_test();
			known = false;
		}
	}
}
K_THREAD_DEFINE(brownout_tid, 1536, trace_thread, NULL, NULL, NULL, 4, 0, 0);
