#ifndef __UART_DBG_H__
#define __UART_DBG_H__

/******************************************************************************
 *
 * Copyright(c) 2007 - 2015 Realtek Corporation. All rights reserved.
 *
 *
 ******************************************************************************/
// UART CMD Service Debug
#define LOG_LEVEL_ERROR         5
#define LOG_LEVEL_WARNING       4
#define LOG_LEVEL_MESSAGE       3
#define LOG_LEVEL_INFO          2

#define UART_SRV_LOG_LEVEL      LOG_LEVEL_WARNING
#define UART_CMD_LOG_LEVEL      LOG_LEVEL_WARNING
#define SLIDING_WIN_LOG_LEVEL   LOG_LEVEL_MESSAGE

#define UART_SRV_ERR(format, ...) \
    do { \
        if (LOG_LEVEL_ERROR >= UART_SRV_LOG_LEVEL) \
            printf("[UART SRV ERR] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_SRV_WARN(format, ...) \
    do { \
        if (LOG_LEVEL_WARNING >= UART_SRV_LOG_LEVEL) \
            printf("[UART SRV WARN] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_SRV_MSG(format, ...) \
    do { \
        if (LOG_LEVEL_MESSAGE >= UART_SRV_LOG_LEVEL) \
            printf("[UART SRV MSG] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_SRV_INFO(format, ...) \
    do { \
        if (LOG_LEVEL_INFO >= UART_SRV_LOG_LEVEL) \
            printf("[UART SRV INFO] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_CMD_ERR(format, ...) \
    do { \
        if (LOG_LEVEL_ERROR >= UART_CMD_LOG_LEVEL) \
            printf("[UART CMD ERR] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_CMD_WARN(format, ...) \
    do { \
        if (LOG_LEVEL_WARNING >= UART_CMD_LOG_LEVEL) \
            printf("[UART CMD WARN] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_CMD_MSG(format, ...) \
    do { \
        if (LOG_LEVEL_MESSAGE >= UART_CMD_LOG_LEVEL) \
            printf("[UART CMD MSG] " format, ##__VA_ARGS__); \
    } while(0)

#define UART_CMD_INFO(format, ...) \
    do { \
        if (LOG_LEVEL_INFO >= UART_CMD_LOG_LEVEL) \
            printf("[UART CMD INFO] " format, ##__VA_ARGS__); \
    } while(0)

#define SLIDING_WIN_ERR(format, ...) \
    do { \
        if (LOG_LEVEL_ERROR >= SLIDING_WIN_LOG_LEVEL) \
            printf("[SLIDING WIN ERR] " format, ##__VA_ARGS__); \
    } while(0)

#define SLIDING_WIN_WARN(format, ...) \
    do { \
        if (LOG_LEVEL_WARNING >= SLIDING_WIN_LOG_LEVEL) \
            printf("[SLIDING WIN WARN] " format, ##__VA_ARGS__); \
    } while(0)

#define SLIDING_WIN_MSG(format, ...) \
    do { \
        if (LOG_LEVEL_MESSAGE >= SLIDING_WIN_LOG_LEVEL) \
            printf("[SLIDING WIN MSG] " format, ##__VA_ARGS__); \
    } while(0)

#define SLIDING_WIN_INFO(format, ...) \
    do { \
        if (LOG_LEVEL_INFO >= SLIDING_WIN_LOG_LEVEL) \
            printf("[SLIDING WIN INFO] " format, ##__VA_ARGS__); \
    } while(0)

#endif //#ifndef __UART_DBG_H__
