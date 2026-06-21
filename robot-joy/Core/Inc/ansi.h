/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __ansi_h
#define __ansi_h

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "ansi_port.h"
#include "stdio.h"

    char ansi_get_char(char x, ansi_st *ansi);
    void ansi_init(ansi_st *ansi);
    void ansi_clear_current_line(ansi_st *ansi);

    extern ansi_st nr_ansi;

#ifdef __cplusplus
}
#endif

#endif
