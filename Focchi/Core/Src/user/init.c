#include "init.h"

void sys_init(void)
{
  position_control_init();
  velocity_control_init();
  current_control_init();
}
