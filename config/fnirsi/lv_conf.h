#pragma once
#define LV_CONF_H
#define LV_COLOR_FORMAT_DEFAULT LV_COLOR_FORMAT_RGB565
#define LV_USE_OS LV_OS_NONE
// The scope and meter share one retained tree. The meter's large glyph masks also use this pool.
#define LV_MEM_SIZE (48 * 1024U)
#define LV_DEF_REFR_PERIOD 20
#define LV_USE_DRAW_DMA2D 0
#define LV_USE_LOG 0
#define LV_USE_ASSERT_NULL 1
#define LV_USE_ASSERT_MALLOC 1
#define LV_USE_THEME_DEFAULT 0
#define LV_USE_FONT_COMPRESSED 1
#define LV_USE_FS_FATFS 0
#define LV_USE_BMP 0
#define LV_FONT_MONTSERRAT_14 1
#define LV_FONT_DEFAULT &lv_font_montserrat_14
