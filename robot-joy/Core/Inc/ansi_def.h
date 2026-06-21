/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __ansi_def_h
#define __ansi_def_h

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ------------------------------------------------------------------*/
#include "shell_config.h"

#define NR_ANSI_CTRL_MAX_LEN 20
#define NR_ANSI_MAX_EX_DATA_NUM 1

    enum
    {
        ANSI_ENABLE_SHOW,
        ANSI_DISABLE_SHOW
    };

    typedef struct nr_ansi_struct
    {
        short p;
        unsigned int counter;
        char current_line[NR_ANSI_LINE_SIZE];

        char combine_buf[NR_ANSI_CTRL_MAX_LEN];
        char cmd_num;
        char combine_state;
    } ansi_st;

    typedef void (*ansi_fun_t)(ansi_st *);

#define NR_ANSI_SET_TEXT(cmd) ((const char *)"\033["##cmd##"m") /** the form of set text font */

/** set the color of background */
#define NR_ANSI_BBLACK "40"
#define NR_ANSI_BRED "41"
#define NR_ANSI_BGREEN "42"
#define NR_ANSI_BGRAY "43"
#define NR_ANSI_BBLUE "44"
#define NR_ANSI_BPURPLE "45"
#define NR_ANSI_BAQUAM "46"
#define NR_ANSI_BWHITE "47"

/** set the color of character */
#define NR_ANSI_FBLACK "30"
#define NR_ANSI_FRED "31"
#define NR_ANSI_FGREEN "32"
#define NR_ANSI_FGRAY "33"
#define NR_ANSI_FBLUE "34"
#define NR_ANSI_FPURPLE "35"
#define NR_ANSI_FAQUAM "36"
#define NR_ANSI_FWHITE "37"

/** special effect */
#define NR_ANSI_NORMAL "0"
#define NR_ANSI_BRIGHT "1"
#define NR_ANSI_UNDERLINE "4"
#define NR_ANSI_FLASH "5"
#define NR_ANSI_INVERSE "7"
#define NR_ANSI_INVISABLE "8"

/****************************************************/

/** clear code */
#define NR_ANSI_CLEAR_RIGHT "\033[K"
#define NR_ANSI_CLEAR_LEFT "\033[1K"
#define NR_ANSI_CLEAR_WHOLE "\033[2K"

#define NR_ANSI_CLEAR_SCREEN "\033[2J"

#define NR_ANSI_HIDE_COURSER "\033[?25l"
#define NR_ANSI_SHOW_COURSER "\033[?25h"

#define NR_ANSI_SET_FONT(cmd) ((const char *)"\033["#cmd"I")
#define NR_ANSI_CLR_R_NCHAR(cmd) ((const char *)"\033["#cmd"X")
#define NR_ANSI_CLR_R_MV_L_NCHAR(cmd) ((const char *)"\033["#cmd"P")

/** move course code */
#define NR_ANSI_MV_L_N(n) ((const char *)"\033["#n"D")
#define NR_ANSI_MV_R_N(n) ((const char *)"\033["#n"C")

#define NR_ANSI_NORMAL "0"
#define NR_ANSI_SONG "1"
#define NR_ANSI_HEI "2"
#define NR_ANSI_KAI "3"

#ifdef __cplusplus
}
#endif

#endif
