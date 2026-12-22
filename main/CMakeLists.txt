idf_component_register(SRCS "mesh_main.c" "mesh_v2_link.c" "scope_proto.c"
                              "scope_cli.c" "hantek_fx2.c" "bulk_tx.c"
                              "km_mesh_netif.c" "scope_flight.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_ledc)
