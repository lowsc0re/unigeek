//
// DebouncedButton timing probe ISR (only built with -DNAV_TIMING_LOG).
//

#include "core/DebouncedButton.h"

#ifdef NAV_TIMING_LOG
#include "hal/gpio_ll.h"

void IRAM_ATTR DebouncedButton::_isr(void* arg) {
  auto* self = static_cast<DebouncedButton*>(arg);
  uint32_t t = (uint32_t)micros();
  uint8_t  l = (uint8_t)gpio_ll_get_level(&GPIO, (gpio_num_t)self->_pin);
  portENTER_CRITICAL_ISR(&self->_mux);
  uint8_t n = self->_edgeCount;
  if (n < kMaxEdges) {
    self->_edgeUs[n]  = t;
    self->_edgeLvl[n] = l;
    self->_edgeCount  = n + 1;
  } else {
    self->_overflow = true;
  }
  portEXIT_CRITICAL_ISR(&self->_mux);
}
#endif
