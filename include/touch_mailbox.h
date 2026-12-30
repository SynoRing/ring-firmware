#ifndef SYNORING_TOUCH_MAILBOX_H_
#define SYNORING_TOUCH_MAILBOX_H_

#include <stdbool.h>
#include <stdint.h>

/* Touch frames waiting for the radio. A frame that could not be sent yet is
 * replaced by the next one, so a slow link shows the current finger position
 * instead of replaying a backlog. Release frames are never replaced: a client
 * that saw a contact always learns that it ended. Not thread-safe. */
#define TOUCH_MAIL_SIZE  72   /* >= synoring_TouchFrame_size, checked where used */
#define TOUCH_MAIL_COUNT 4    /* two whole contacts: latest position + release each */

struct touch_mail {
	uint8_t data[TOUCH_MAIL_SIZE];
	uint16_t len;
	bool release;
};

struct touch_mailbox {
	struct touch_mail slot[TOUCH_MAIL_COUNT];
	uint8_t count;
	uint32_t replaced;  /* frames overwritten before they were sent */
};

/* false: len does not fit; nothing stored. */
bool touch_mailbox_put(struct touch_mailbox *m, const uint8_t *data, uint16_t len, bool release);
/* Oldest frame first. false: empty. */
bool touch_mailbox_take(struct touch_mailbox *m, struct touch_mail *out);
void touch_mailbox_clear(struct touch_mailbox *m);

#endif /* SYNORING_TOUCH_MAILBOX_H_ */
