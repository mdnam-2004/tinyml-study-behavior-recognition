# Embed the broker CA from broker/certs/ca.crt (git-ignored, created by
# broker/generate_certs.sh). Without it an empty file is embedded and the
# firmware only supports a plain mqtt:// broker URI.
set(ca_src "${CMAKE_CURRENT_LIST_DIR}/../../../../broker/certs/ca.crt")
set(ca_dst "${CMAKE_CURRENT_BINARY_DIR}/ca.crt")

if(EXISTS "${ca_src}")
    configure_file("${ca_src}" "${ca_dst}" COPYONLY)
else()
    message(WARNING "broker/certs/ca.crt not found: MQTT over TLS disabled")
    file(WRITE "${ca_dst}" "")
endif()

idf_component_register(
    SRCS "mqtt_cert.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "${ca_dst}"
)
