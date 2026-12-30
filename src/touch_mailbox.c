#include "touch_mailbox.h"
#include <string.h>

bool touch_mailbox_put(struct touch_mailbox *m, const uint8_t *data, uint16_t len, bool release)
{
	if (len > TOUCH_MAIL_SIZE) return false;
	struct touch_mail *tail = m->count ? &m->slot[m->count - 1] : NULL;
	/* Only a position frame may be replaced, and only by the frame that
	 * follows it. With every slot taken the newest frame replaces the tail
	 * whatever it is: the two oldest contacts stay intact. */
	if (tail && (!tail->release || m->count == TOUCH_MAIL_COUNT)) m->replaced++;
	else tail = &m->slot[m->count++];
	memcpy(tail->data, data, len);
	tail->len = len;
	tail->release = release;
	return true;
}

bool touch_mailbox_take(struct touch_mailbox *m, struct touch_mail *out)
{
	if (!m->count) return false;
	*out = m->slot[0];
	m->count--;
	memmove(&m->slot[0], &m->slot[1], m->count * sizeof(m->slot[0]));
	return true;
}

void touch_mailbox_clear(struct touch_mailbox *m)
{
	m->count = 0;
}
