idf_component_register(SRCS "main.cpp"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES 
                        esp_lcd 
                        esp_lvgl_port 
                        esp_driver_uart 
                        esp_driver_i2c 
                        esp_driver_spi 
                        nvs_flash 
                        esp_wifi 
                        esp_event
                        blynk-library) # Thêm dòng này vào đây!