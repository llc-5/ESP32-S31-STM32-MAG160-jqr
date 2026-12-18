idf_component_register(
    SRCS "main.c" "thermal_preview.c" "uart_link.c" "cmd_link.c" "web_monitor.c" "guard.c"
         "audio/board_audio.c" "audio/voice_ai.c" "audio/voice_prompt.c"
         "audio/llm_client.c" "audio/ds_tts.c"
    INCLUDE_DIRS "." "audio"
)

# 把 spiffs/ 目录打包成 storage 分区的文件系统镜像，并随 idf.py flash 一起烧录。
# 改网页时只需重新执行 idf.py flash（或 spiffs-flash），不必重编译 C 代码。
spiffs_create_partition_image(storage ../spiffs FLASH_IN_PROJECT)
