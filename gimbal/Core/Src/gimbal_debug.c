/**
 * @file    gimbal_debug.c
 * @brief   ASCII G_TEST command parser.
 */
#include "gimbal_debug.h"
#include <string.h>

#define G_TEST_LINE_MAX 48U

GimbalDebug_t gimbal_debug = {0};

static char line_buf[G_TEST_LINE_MAX];
static uint8_t line_len = 0;

static char upper_char(char c)
{
    if ((c >= 'a') && (c <= 'z')) return (char)(c - 'a' + 'A');
    return c;
}

static void normalize_line(char *line)
{
    char *read = line;
    char *write = line;
    uint8_t last_space = 1U;

    while (*read != '\0')
    {
        char c = upper_char(*read++);
        if ((c == '\r') || (c == '\n') || (c == '\t'))
            c = ' ';

        if (c == ' ')
        {
            if (last_space == 0U)
            {
                *write++ = c;
                last_space = 1U;
            }
        }
        else
        {
            *write++ = c;
            last_space = 0U;
        }
    }

    if ((write > line) && (*(write - 1) == ' '))
        write--;
    *write = '\0';
}

void GimbalDebug_SetMode(GimbalTestMode_t mode)
{
    gimbal_debug.mode = mode;
    gimbal_debug.mode_start_tick = HAL_GetTick();
    gimbal_debug.command_count++;
}

static void handle_line(void)
{
    normalize_line(line_buf);

    if ((strcmp(line_buf, "G_TEST MODE0") == 0) ||
        (strcmp(line_buf, "G_TEST NORMAL") == 0) ||
        (strcmp(line_buf, "G_TEST EXIT") == 0))
    {
        GimbalDebug_SetMode(G_TEST_MODE_NORMAL);
    }
    else if ((strcmp(line_buf, "G_TEST MODE1") == 0) ||
             (strcmp(line_buf, "G_TEST YAW") == 0))
    {
        GimbalDebug_SetMode(G_TEST_MODE_YAW);
    }
    else if ((strcmp(line_buf, "G_TEST MODE2") == 0) ||
             (strcmp(line_buf, "G_TEST PITCH") == 0))
    {
        GimbalDebug_SetMode(G_TEST_MODE_PITCH);
    }
    else if ((strcmp(line_buf, "G_TEST MODE3") == 0) ||
             (strcmp(line_buf, "G_TEST BOTH") == 0))
    {
        GimbalDebug_SetMode(G_TEST_MODE_BOTH);
    }
    else if ((strcmp(line_buf, "G_TEST MODE4") == 0) ||
             (strcmp(line_buf, "G_TEST STABILIZE") == 0) ||
             (strcmp(line_buf, "G_TEST STABLE") == 0))
    {
        GimbalDebug_SetMode(G_TEST_MODE_STABILIZE);
    }
    else if ((strcmp(line_buf, "G_TEST STOP") == 0) ||
             (strcmp(line_buf, "G_TEST MODE5") == 0))
    {
        GimbalDebug_SetMode(G_TEST_MODE_STOP);
    }
    else if (line_buf[0] != '\0')
    {
        gimbal_debug.bad_command_count++;
    }
}

void GimbalDebug_Init(void)
{
    memset((void *)&gimbal_debug, 0, sizeof(gimbal_debug));
    line_len = 0;
    line_buf[0] = '\0';
}

void GimbalDebug_ParseByte(uint8_t byte)
{
    char c = (char)byte;

    if ((c == '\n') || (c == '\r'))
    {
        line_buf[line_len] = '\0';
        handle_line();
        line_len = 0;
        return;
    }

    if ((byte < 0x20U) || (byte > 0x7EU))
    {
        return;
    }

    if ((line_len == 0U) && (c != 'G') && (c != 'g'))
    {
        return;
    }

    if (line_len < (G_TEST_LINE_MAX - 1U))
    {
        line_buf[line_len++] = c;
    }
    else
    {
        line_len = 0;
        gimbal_debug.bad_command_count++;
    }
}

GimbalTestMode_t GimbalDebug_GetMode(void)
{
    return gimbal_debug.mode;
}
