/*******************************************************************************
 * The down arrow of "More ↓" (IBM Plex Sans 12's line metrics), kept as drawn
 * since the menus were designed: one glyph, U+2193. Not generated: build_fonts.py
 * makes it the fallback of openosc_ui_12, its own fallback the CJK subset.
 ******************************************************************************/

#include "lvgl.h"

#ifndef OPENOSC_ARROWS_12
#define OPENOSC_ARROWS_12 1
#endif

#if OPENOSC_ARROWS_12

static LV_ATTRIBUTE_LARGE_CONST const uint8_t glyph_bitmap[] = {
    /* U+2193 "↓" */
    0x0, 0x15, 0x0, 0x0, 0x3e, 0x0, 0x0, 0x3e,
    0x0, 0x0, 0x3e, 0x0, 0x0, 0x3e, 0x0, 0x1,
    0x3e, 0x1, 0x1e, 0x6d, 0x7b, 0x5, 0xff, 0xd1,
    0x0, 0x5d, 0x10, 0x0, 0x0, 0x0
};

static const lv_font_fmt_txt_glyph_dsc_t glyph_dsc[] = {
    {.bitmap_index = 0, .adv_w = 0, .box_w = 0, .box_h = 0, .ofs_x = 0, .ofs_y = 0} /* id = 0 reserved */,
    {.bitmap_index = 0, .adv_w = 164, .box_w = 6, .box_h = 10, .ofs_x = 2, .ofs_y = -1}
};

static const lv_font_fmt_txt_cmap_t cmaps[] = {
    {
        .range_start = 8595, .range_length = 1, .glyph_id_start = 1,
        .unicode_list = NULL, .glyph_id_ofs_list = NULL, .list_length = 0, .type = LV_FONT_FMT_TXT_CMAP_FORMAT0_TINY
    }
};

static const lv_font_fmt_txt_dsc_t font_dsc = {
    .glyph_bitmap = glyph_bitmap,
    .glyph_dsc = glyph_dsc,
    .cmaps = cmaps,
    .kern_dsc = NULL,
    .kern_scale = 0,
    .cmap_num = 1,
    .bpp = 4,
    .kern_classes = 0,
    .bitmap_format = 0,
};

extern const lv_font_t openosc_cjk_12;

const lv_font_t openosc_arrows_12 = {
    .get_glyph_dsc = lv_font_get_glyph_dsc_fmt_txt,
    .get_glyph_bitmap = lv_font_get_bitmap_fmt_txt,
    .line_height = 14,
    .base_line = 3,
    .subpx = LV_FONT_SUBPX_NONE,
    .underline_position = -1,
    .underline_thickness = 1,
    .dsc = &font_dsc,
#if !defined(OPENOSC_FNIRSI_2C53T)
    .fallback = &openosc_cjk_12,
#endif
    .user_data = NULL,
};

#endif /*#if OPENOSC_ARROWS_12*/
