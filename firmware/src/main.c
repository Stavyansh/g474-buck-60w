/* g474-buck-60w: 18-28 V in, 3.3-12 V out, 10 A or 60 W. The control loop runs in the ADC interrupt (hw.c). */
#include "console.h"
#include "supply.h"

void hw_init(void);
void hw_watchdog_start(void);
void hw_watchdog_feed(void);
extern volatile uint32_t hw_ms;

int main(void)
{
  hw_init();
  supply_init();
  console_init();
  hw_watchdog_start();
  uint32_t done = hw_ms;
  while (1) {
    uint32_t now = hw_ms;
    if (now != done) {
      supply_tick(now - done);
      done = now;
      hw_watchdog_feed();
    }
    console_poll();
  }
}
