# safenet_proto.h and sn_link.h live at the repo root.
idf_component_register(SRCS "main.c" "anchor.c" "root.c" "sn_locate.c"
                         "sn_voice_relay.c" "sn_voice_test.c" "sn_pi_link.c"
                         "sn_calls.c" "sn_calls_root.c"
                         "sn_prov_esp.c" "../../sn_prov/sn_prov_parse.c"
                    INCLUDE_DIRS "." "../.."
                    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_wifi esp_netif
                                  esp_event nvs_flash esp_timer)
