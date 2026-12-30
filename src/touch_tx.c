#include "touch_tx.h"
#include "touch_mailbox.h"
#include "ble_service.h"
#include "synoring.pb.h"
#include <zephyr/kernel.h>

BUILD_ASSERT(TOUCH_MAIL_SIZE >= synoring_TouchFrame_size);

/* One frame on the air and one behind it. More would only be frames the
 * client sees late: on a 45 ms link each extra frame is one more interval. */
#define TOUCH_TX_IN_FLIGHT 2
/* The stack reports no completion for a frame it drops on an error, so a slot
 * could stay taken for good. With a 6 s supervision timeout a live link has
 * sent or lost a frame long before this. */
#define TOUCH_TX_RECLAIM_MS 10000

static struct touch_mailbox box;
static K_MUTEX_DEFINE(box_lock);
static K_SEM_DEFINE(box_ready, 0, 1);
static K_SEM_DEFINE(slots, TOUCH_TX_IN_FLIGHT, TOUCH_TX_IN_FLIGHT);

static void frame_sent(void)
{
	k_sem_give(&slots);
}

void touch_tx_submit(const uint8_t *data, uint16_t len, bool release)
{
	k_mutex_lock(&box_lock, K_FOREVER);
	(void)touch_mailbox_put(&box, data, len, release);
	k_mutex_unlock(&box_lock);
	k_sem_give(&box_ready);
}

void touch_tx_disconnected(void)
{
	k_mutex_lock(&box_lock, K_FOREVER);
	touch_mailbox_clear(&box);
	k_mutex_unlock(&box_lock);
	for (int i = 0; i < TOUCH_TX_IN_FLIGHT; i++) k_sem_give(&slots);
}

static void touch_tx_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	for (;;) {
		k_sem_take(&box_ready, K_FOREVER);
		for (;;) {
			/* Wait for room first and pick the frame afterwards: whatever
			 * arrives during the wait replaces the stale one. */
			if (k_sem_take(&slots, K_MSEC(TOUCH_TX_RECLAIM_MS))) {
				if (!ble_connected()) touch_tx_disconnected();
			}
			struct touch_mail mail;
			k_mutex_lock(&box_lock, K_FOREVER);
			bool have = touch_mailbox_take(&box, &mail);
			k_mutex_unlock(&box_lock);
			if (!have) { k_sem_give(&slots); break; }
			/* May wait for a buffer when the IMU stream fills the stack;
			 * that is why this is not the touch sampling thread. */
			if (ble_notify_touch(mail.data, mail.len, frame_sent)) k_sem_give(&slots);
		}
	}
}
K_THREAD_DEFINE(touch_tx_tid, 1536, touch_tx_thread, NULL, NULL, NULL, 7, 0, 0);
