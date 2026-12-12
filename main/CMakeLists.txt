# The firmware; the core (../core) is shared with the PC tests.
idf_component_register(
    SRCS "main.c" "board.c" "lv_mem_psram.c" "ui.c" "ui_prod.c" "ui_settings.c" "ui_kit.c" "ui_vis.c" "liza_logo.c" "usb_core.c" "mic.c" "analyser.c" "audio_out.c" "measure.c" "sd.c"
         "../core/fft.c" "../core/rta.c" "../core/pcm.c" "../core/gen.c" "../core/meas.c" "../core/cfft.c" "../core/mfile.c" "../core/ptest.c" "../core/cal.c"
    INCLUDE_DIRS "." "../core"
)

# LVGL calls the PSRAM memory functions in lv_mem_psram.c, but it is linked after
# this component, so make sure the linker keeps them.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u lv_malloc_core")
