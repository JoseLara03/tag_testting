#ifndef TAG_UI_H_
#define TAG_UI_H_

#include <stdint.h>

/* Start the UI thread: button gesture handling + LED feedback. */
void tag_ui_init(void);

/* Blink the LED blue at 4 Hz for duration_ms (identify, from a CONFIG_SET).
 * The HELP red pattern wins while tag_alert_active(). Callable from any
 * thread (one volatile deadline); the UI thread animates it. */
void tag_ui_identify(uint32_t duration_ms);

#endif /* TAG_UI_H_ */
