/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __nr_micro_shell_config_h
#define __nr_micro_shell_config_h

#ifdef __cplusplus
extern "C"
{
#endif

#ifndef PKG_USING_NR_MICRO_SHELL
/* ANSI command line buffer size. */
#define NR_ANSI_LINE_SIZE 512

/* Maximum user name length. */
#define NR_SHELL_USER_NAME_MAX_LENGTH 30

/* Maximum command name length. */
#define NR_SHELL_CMD_NAME_MAX_LENGTH 10

/* Command line buffer size. */
#define NR_SHELL_CMD_LINE_MAX_LENGTH NR_ANSI_LINE_SIZE

/* The maximum number of parameters in the command. */
#define NR_SHELL_CMD_PARAS_MAX_NUM 10

/* Command stores the most history commands (the maximum number here refers to the maximum number of commands that can be stored. When the history command line cache is full, it will automatically release the earliest command record) */
#define NR_SHELL_MAX_CMD_HISTORY_NUM 3

/* History command cache length */
#define NR_SHELL_CMD_HISTORY_BUF_LENGTH 253

/* The user's name. */
#define NR_SHELL_USER_NAME "robot-joy:"

/*
0: \n
1: \r
2: \r\n
*/
#define NR_SHELL_END_OF_LINE 1

/* Weather the terminal support all ANSI codes. */
// #define NR_SHLL_FULL_ANSI 1

/* Show logo or not. */
#define NR_SHELL_SHOW_LOG

// /* Use NR_SHELL_CMD_EXPORT() or not */
// #define NR_SHELL_USING_EXPORT_CMD

/* If you use RTOS, you may need to do some special processing for printf(). */
#define shell_printf(fmt, args...)  do { printf(fmt, ##args); fflush(stdout);} while (0);

#endif

#ifdef __cplusplus
}
#endif

#endif
