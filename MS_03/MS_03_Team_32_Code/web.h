// web.h - MS3 network task (FreeRTOS): Wi-Fi + web server. See web.c.
//   priority 1 (lowest application task: a page refresh can wait a few ms)
//   stack    1024 words (Wi-Fi setup and printf with lwIP calls need more than the others)
#ifndef WEB_H
#define WEB_H

#include <stdbool.h>
#include <stdint.h>

#define WEB_PRIORITY      1u
#define WEB_STACK_WORDS   1024u

bool     web_start(void);
uint32_t web_stack_free_words(void);

#endif // WEB_H
