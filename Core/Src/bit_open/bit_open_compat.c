#include "FSM_Config.h"
#include <stdint.h>
FSM_ShootingConfigTypeDef shooting_fsm;
uint8_t shooting_start_state;

/* The imported matrix library contains desktop-only system("pause") calls
 * in diagnostic paths. Embedded builds have no command shell; MicroLIB also
 * does not provide system(). Keep those paths linkable and report unsupported. */
#ifdef __MICROLIB
int system(const char *command)
{
    (void)command;
    return -1;
}
#endif
