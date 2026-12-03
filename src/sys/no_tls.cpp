#include "no_tls.h"

#include "sdkconfig.h"

#if CONFIG_FUGU_WITH_HTTPS && !CONFIG_ESP_TLS_USING_MBEDTLS
#error "CONFIG_FUGU_WITH_HTTPS needs CONFIG_ESP_TLS_USING_MBEDTLS: an existing sdkconfig overrides sdkconfig.d/tls, delete it"
#endif
// esp_crypto_sha1/base64 fail on the stub stack (except with CONFIG_FUGU_WITH_HA_BMS), https/mqtts/PSK need a real one
#if CONFIG_ESP_TLS_CUSTOM_STACK && (CONFIG_ESP_HTTP_CLIENT_ENABLE_BASIC_AUTH || \
    CONFIG_ESP_HTTP_CLIENT_ENABLE_DIGEST_AUTH || CONFIG_MQTT_TRANSPORT_WEBSOCKET || \
    CONFIG_ESP_HTTP_CLIENT_ENABLE_HTTPS || CONFIG_MQTT_TRANSPORT_SSL || CONFIG_ESP_TLS_PSK_VERIFICATION)
#error "HTTP auth, ws://, https://, mqtts:// and TLS PSK need CONFIG_ESP_TLS_USING_MBEDTLS (CONFIG_FUGU_WITH_HTTPS)"
#endif

#if CONFIG_ESP_TLS_CUSTOM_STACK
#include <esp_log.h>
#include <esp_tls.h>
#include <esp_tls_custom_stack.h>
#if CONFIG_FUGU_WITH_HA_BMS
#include <mbedtls/base64.h>
#include <psa/crypto.h>
#endif

// esp-tls without a TLS stack: plain TCP (mqtt://, http://) still runs through esp_tls, which calls net_init and
// conn_delete on every connection; TLS connections fail.
void noTlsRegister() {
    static esp_tls_stack_ops_t ops{};
    ops.version = ESP_TLS_STACK_OPS_VERSION;
    ops.create_ssl_handle = [](void *, const char *, size_t, const void *, esp_tls_t *, void *) -> esp_err_t {
        ESP_LOGE("tls", "no TLS in this build (CONFIG_FUGU_WITH_HTTPS)");
        return ESP_ERR_NOT_SUPPORTED;
    };
    ops.handshake = [](void *, esp_tls_t *, const esp_tls_cfg_t *) { return -1; };
    ops.read = [](void *, esp_tls_t *, char *, size_t) -> ssize_t { return -1; };
    ops.write = [](void *, esp_tls_t *, const char *, size_t) -> ssize_t { return -1; };
    ops.conn_delete = [](void *, esp_tls_t *) {};
    ops.net_init = [](void *, esp_tls_t *) {};
    ops.get_ssl_context = [](void *, esp_tls_t *) -> void * { return nullptr; };
    ops.get_bytes_avail = [](void *, esp_tls_t *) -> ssize_t { return 0; }; // polled on plain TCP too
    ops.init_global_ca_store = [](void *) -> esp_err_t { return ESP_ERR_NOT_SUPPORTED; };
    ops.set_global_ca_store = [](void *, const unsigned char *, const unsigned int) -> esp_err_t {
        return ESP_ERR_NOT_SUPPORTED;
    };
    ops.get_global_ca_store = [](void *) -> void * { return nullptr; };
    ops.free_global_ca_store = [](void *) {};
    ops.get_ciphersuites_list = [](void *) -> const int * { return nullptr; };
#if CONFIG_FUGU_WITH_HA_BMS
    // the ws:// upgrade key (esp_transport_ws)
    ops.crypto_sha1 = [](void *, const unsigned char *in, size_t n, unsigned char out[20]) -> int {
        size_t l;
        return psa_hash_compute(PSA_ALG_SHA_1, in, n, out, 20, &l) == PSA_SUCCESS ? 0 : -1;
    };
    ops.crypto_base64_encode = [](void *, unsigned char *dst, size_t dlen, size_t *olen, const unsigned char *src,
                                  size_t slen) { return mbedtls_base64_encode(dst, dlen, olen, src, slen); };
#endif
    if (esp_tls_register_stack(&ops, nullptr) != ESP_OK) ESP_LOGE("tls", "no-TLS stub not registered");
}
#endif
