idf_component_register(SRCS "root.c" "sn_locate.c" "sn_calls.c" "sn_calls_root.c"
                            "sn_pi_link.c" "sn_voice_test.c"
                            "sn_remind_core.c" "sn_remind.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES sn_esp_core esp_driver_uart esp_driver_gpio esp_wifi
                                  esp_netif esp_event esp_timer)
