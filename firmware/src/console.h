/* Text commands over the serial port on J5 (115200 baud, 8N1, 3.3 V). */
#ifndef CONSOLE_H
#define CONSOLE_H

void console_init(void);
void console_char(char c);
void console_poll(void);     /* call often: takes typed input, reports shutdowns, prints long lists in pieces */

#define CONSOLE_LOST 0x18     /* stands for characters that were lost on the way: the line is dropped */
#define CONSOLE_ROOM 1500    /* free bytes in the output buffer before a command is taken; no reply is longer */

#endif
