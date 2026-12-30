#include "devlog.h"
#include "ble_service.h"
#include "proto_io.h"
#include "synoring.pb.h"
#include <stdarg.h>
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

int devlog(const char *fmt, ...)
{
	synoring_Event ev = synoring_Event_init_zero;
	ev.which_event = synoring_Event_log_tag;
	ev.event.log.level = synoring_LogLevel_LOG_INF;
	ev.event.log.t_ms = (uint64_t)k_uptime_get();

	va_list ap;
	va_start(ap, fmt);
	vsnprintk(ev.event.log.text, sizeof(ev.event.log.text), fmt, ap);
	va_end(ap);

	uint8_t buf[synoring_Event_size + 16];	/* schema-drift headroom, as send_ack */
	size_t len = 0;
	if (!proto_encode(synoring_Event_fields, &ev, buf, sizeof(buf), &len)) {
		return -EINVAL;
	}
	return ble_notify_event(buf, (uint16_t)len);
}
