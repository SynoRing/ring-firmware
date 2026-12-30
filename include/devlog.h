#ifndef SYNORING_DEVLOG_H_
#define SYNORING_DEVLOG_H_

/*
 * Push a short formatted line to the host as an Event.log notification
 * (LogMessage.text, 63 chars max). Returns 0 on success, -EACCES when the
 * host has not subscribed to events, or the bt_gatt_notify error. Thread
 * context only; may block briefly waiting for a TX buffer.
 */
int devlog(const char *fmt, ...);

#endif /* SYNORING_DEVLOG_H_ */
