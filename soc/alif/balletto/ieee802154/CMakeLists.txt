
zephyr_include_directories(include)
zephyr_include_directories(
  ieee802154/include
  ieee802154/src
)
zephyr_sources(src/alif_ahi.c src/alif_mac154_api.c src/ahi_msg_lib.c)

zephyr_library_sources_ifdef(CONFIG_IEEE802154_ALIF_TX_ENCRYPT
  src/alif_mac154_parser.c
  src/alif_mac154_key_storage.c
  src/alif_mac154_ccm_encode.c
)

zephyr_library_sources_ifdef(CONFIG_IEEE802154_ALIF_SHELL src/alif_ieee802154_shell.c)

if(CONFIG_OPENTHREAD)
  zephyr_sources(src/alif_ot_plf.c)
endif()

if(CONFIG_IEEE802154_ALIF_TX_ENCRYPT)
zephyr_library_link_libraries_ifdef(CONFIG_MBEDTLS mbedTLS)
endif()


