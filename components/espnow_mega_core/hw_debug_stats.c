// SPDX-License-Identifier: Apache-2.0
#include "hw_debug_stats.h"
#include "sdkconfig.h"

#if defined(CONFIG_SOC_WIFI_HE_SUPPORT) && (defined(CONFIG_BENCH_HW_STATS_DEBUG) || defined(CONFIG_VIDEO_HW_STATS_DEBUG))

#include <inttypes.h>
#include <string.h>
#include "esp_log.h"
#include "esp_wifi_he.h"
#include "esp_private/esp_wifi_he_private.h"

void hw_debug_stats_init(void)
{
    esp_wifi_enable_tx_statistics(ESP_WIFI_ACI_BE, true);
    esp_wifi_enable_tx_statistics(ESP_WIFI_ACI_VO, true);
    esp_wifi_enable_rx_statistics(true, false);

    esp_wifi_clr_tx_statistics(ESP_WIFI_ACI_BE);
    esp_wifi_clr_tx_statistics(ESP_WIFI_ACI_VO);
    esp_wifi_clr_rx_statistics(8); /* clears TID 0 and TID 7 */
    esp_test_clr_rx_error_occurs();
    esp_test_clr_hw_statistics();
}

void hw_debug_stats_dump(const char *tag, const char *role)
{
    esp_test_tx_statistics_t tx_be = {0}, tx_vo = {0};
    esp_test_tx_fail_statistics_t fail_be = {0}, fail_vo = {0};
    esp_test_rx_statistics_t rx_st = {0};
    esp_test_rx_error_occurs_t err_occ = {0};
    esp_test_hw_rx_statistics_t hw_rx = {0};

    esp_wifi_get_tx_statistics(ESP_WIFI_ACI_BE, &tx_be, &fail_be);
    esp_wifi_get_tx_statistics(ESP_WIFI_ACI_VO, &tx_vo, &fail_vo);
    esp_wifi_get_rx_statistics(0, &rx_st);
    esp_test_get_rx_error_occurs(&err_occ);
    esp_test_get_hw_rx_statistics(&hw_rx);

    uint32_t tx_succ   = tx_be.tx_succ    + tx_vo.tx_succ;
    uint32_t tx_retry  = tx_be.retry_edca + tx_vo.retry_edca;
    uint32_t tx_col    = tx_be.collision  + tx_vo.collision;
    uint32_t tx_to     = tx_be.timeout    + tx_vo.timeout;
    uint32_t tx_nomem  = tx_be.tx_no_mem  + tx_vo.tx_no_mem;
    /* fail_be.count is total TX completions tracked (denominator), not failure count */
    uint32_t tx_cnt    = fail_be.count    + fail_vo.count;

    ESP_LOGI(tag,
             "HW_STATS[%s] TX(succ=%" PRIu32 " retry=%" PRIu32 " col=%" PRIu32
             " to=%" PRIu32 " cnt=%" PRIu32 " nomem=%" PRIu32 ") "
             "RX(ht=%" PRIu32 " ht_rty=%" PRIu32 " noeb=%" PRIu32 " leg=%" PRIu32 ") "
             "ERR(fcs=%u abort=%u pwrdrop=%u htsig=%u bfull=%u fifo=%u occ=%" PRIu32 ")",
             role, tx_succ, tx_retry, tx_col, tx_to, tx_cnt, tx_nomem,
             rx_st.ht, rx_st.ht_retry, rx_st.ht_noeb, rx_st.legacy,
             hw_rx.rx_fcs_err, hw_rx.rx_abort, hw_rx.nrx_err_pwrdrop,
             hw_rx.nrx_htsig_err, hw_rx.rx_buf_fullcnt, hw_rx.rx_fifo_ovfcnt,
             err_occ.tot);

    esp_wifi_clr_tx_statistics(ESP_WIFI_ACI_BE);
    esp_wifi_clr_tx_statistics(ESP_WIFI_ACI_VO);
    esp_wifi_clr_rx_statistics(8);
    esp_test_clr_rx_error_occurs();
    esp_test_clr_hw_statistics();
}

bool hw_debug_stats_peek_tx_retry(uint32_t *out_retry, uint32_t *out_cnt)
{
    esp_test_tx_statistics_t tx_be = {0}, tx_vo = {0};
    esp_test_tx_fail_statistics_t fail_be = {0}, fail_vo = {0};
    esp_wifi_get_tx_statistics(ESP_WIFI_ACI_BE, &tx_be, &fail_be);
    esp_wifi_get_tx_statistics(ESP_WIFI_ACI_VO, &tx_vo, &fail_vo);
    if (out_retry) *out_retry = tx_be.retry_edca + tx_vo.retry_edca;
    if (out_cnt)   *out_cnt   = fail_be.count + fail_vo.count;
    return true;
}

#else

void hw_debug_stats_init(void) {}
void hw_debug_stats_dump(const char *tag, const char *role)
{
    (void)tag;
    (void)role;
}

bool hw_debug_stats_peek_tx_retry(uint32_t *out_retry, uint32_t *out_cnt)
{
    if (out_retry) *out_retry = 0U;
    if (out_cnt)   *out_cnt   = 0U;
    return false;
}

#endif
