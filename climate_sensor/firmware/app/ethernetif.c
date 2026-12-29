/* Follows the LwIP example for the NUCLEO-F767ZI in STM32CubeF7,
 * Copyright (c) 2016 STMicroelectronics, BSD-3-Clause, see third_party/hal/LICENSE.md.
 * Changed: plain FreeRTOS, one task for the peripheral, hardware time stamps. */
#include "ethernetif.h"

#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "config.h"
#include "lan8742.h"
#include "lwip/etharp.h"
#include "lwip/memp.h"
#include "lwip/prot/ip.h"
#include "lwip/tcpip.h"
#include "ptp_clock.h"
#include "semphr.h"
#include "stm32f7xx_hal.h"
#include "task.h"

#define RX_BUFFERS 12 /* more than ETH_RX_DESC_CNT: some are in use by lwIP */
#define TX_TRIES 10

#define EVENT_RX 1u
#define EVENT_TX 2u

#define FIRST_REVISION 0x1000u /* chip revision A */

typedef struct {
    struct pbuf_custom pbuf; /* first, so that a pbuf pointer is also an rx_buffer_t pointer */
    int64_t time_ns;
    uint8_t data[ETH_RX_BUF_SIZE] __ALIGNED(4);
} rx_buffer_t;

LWIP_MEMPOOL_DECLARE(RX_POOL, RX_BUFFERS, sizeof(rx_buffer_t), "rx");

static ETH_HandleTypeDef eth;
static ETH_DMADescTypeDef rx_descriptors[ETH_RX_DESC_CNT] __ALIGNED(32);
static ETH_DMADescTypeDef tx_descriptors[ETH_TX_DESC_CNT] __ALIGNED(32);
static ETH_TxPacketConfig tx_config;
static uint8_t mac[6] = BOARD_MAC;

static lan8742_Object_t phy;
static TaskHandle_t eth_task;
static SemaphoreHandle_t tx_lock; /* the HAL's list of frames being sent */
static volatile bool rx_starved;  /* a descriptor is waiting for a free buffer */

static struct pbuf *ntp_frame; /* protected by tx_lock */
static int64_t ntp_tx_time_ns; /* 0 = none */

/* -- interrupt ------------------------------------------------------------------------ */

void ETH_IRQHandler(void)
{
    HAL_ETH_IRQHandler(&eth);
}

static void notify(uint32_t event)
{
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(eth_task, event, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
}

void HAL_ETH_RxCpltCallback(ETH_HandleTypeDef *heth)
{
    (void)heth;
    notify(EVENT_RX);
}

void HAL_ETH_TxCpltCallback(ETH_HandleTypeDef *heth)
{
    (void)heth;
    notify(EVENT_TX);
}

void HAL_ETH_ErrorCallback(ETH_HandleTypeDef *heth)
{
    if (HAL_ETH_GetDMAError(heth) & ETH_DMASR_RBUS)
        notify(EVENT_RX);
}

/* -- receiving ------------------------------------------------------------------------ */

static void rx_buffer_free(struct pbuf *p)
{
    LWIP_MEMPOOL_FREE(RX_POOL, p);
    if (rx_starved) {
        rx_starved = false;
        xTaskNotify(eth_task, EVENT_RX, eSetBits);
    }
}

/* The HAL needs a buffer for a descriptor. */
void HAL_ETH_RxAllocateCallback(uint8_t **data)
{
    rx_buffer_t *buffer = (rx_buffer_t *)LWIP_MEMPOOL_ALLOC(RX_POOL);
    if (buffer == NULL) {
        rx_starved = true;
        *data = NULL;
        return;
    }
    *data = buffer->data;
    buffer->pbuf.custom_free_function = rx_buffer_free;
    pbuf_alloced_custom(PBUF_RAW, 0, PBUF_REF, &buffer->pbuf, buffer->data, ETH_RX_BUF_SIZE);
}

/* The HAL has received data into a buffer. Every buffer holds a whole frame. */
void HAL_ETH_RxLinkCallback(void **start, void **end, uint8_t *data, uint16_t length)
{
    rx_buffer_t *buffer = (rx_buffer_t *)(data - offsetof(rx_buffer_t, data));
    struct pbuf *p = &buffer->pbuf.pbuf;
    p->next = NULL;
    p->len = p->tot_len = length;
    if (*start == NULL)
        *start = p;
    else
        pbuf_cat(*start, p);
    *end = p;
}

static int64_t to_ns(const ETH_TimeStampTypeDef *stamp)
{
    return (int64_t)stamp->TimeStampHigh * 1000000000LL + stamp->TimeStampLow;
}

static void receive_all(struct netif *netif)
{
    struct pbuf *p = NULL;
    while (HAL_ETH_ReadData(&eth, (void **)&p) == HAL_OK && p != NULL) {
        ((rx_buffer_t *)p)->time_ns = to_ns(&eth.RxDescList.TimeStamp);
        if (netif->input(p, netif) != ERR_OK)
            pbuf_free(p);
        p = NULL;
    }
}

bool ethernetif_rx_time(const struct pbuf *p, int64_t *time_ns)
{
    if (!(p->flags & PBUF_FLAG_IS_CUSTOM)
        || ((const struct pbuf_custom *)p)->custom_free_function != rx_buffer_free)
        return false;
    *time_ns = ((const rx_buffer_t *)p)->time_ns;
    return true;
}

/* -- sending -------------------------------------------------------------------------- */

static bool is_ntp_request(const struct pbuf *p)
{
    const uint8_t *frame = p->payload;
    return p->len >= SIZEOF_ETH_HDR + 28 && frame[12] == 0x08 && frame[13] == 0x00 /* IPv4 */
           && frame[14] == 0x45 && frame[23] == IP_PROTO_UDP
           && (frame[36] << 8 | frame[37]) == TIME_PORT;
}

/* Called by HAL_ETH_ReleaseTxPacket() for a frame that has been sent with a time stamp. */
void HAL_ETH_TxPtpCallback(uint32_t *packet, ETH_TimeStampTypeDef *stamp)
{
    if ((struct pbuf *)packet != ntp_frame)
        return;
    taskENTER_CRITICAL();
    ntp_tx_time_ns = to_ns(stamp);
    taskEXIT_CRITICAL();
    ntp_frame = NULL;
}

void HAL_ETH_TxFreeCallback(uint32_t *packet)
{
    if ((struct pbuf *)packet == ntp_frame) /* sent, but without a time stamp */
        ntp_frame = NULL;
    pbuf_free((struct pbuf *)packet);
}

bool ethernetif_take_ntp_tx_time(int64_t *time_ns)
{
    taskENTER_CRITICAL();
    *time_ns = ntp_tx_time_ns;
    ntp_tx_time_ns = 0;
    taskEXIT_CRITICAL();
    return *time_ns != 0;
}

static err_t transmit(struct netif *netif, struct pbuf *p)
{
    (void)netif;
    ETH_BufferTypeDef buffers[ETH_TX_DESC_CNT] = {0};
    uint32_t n = 0;
    for (struct pbuf *q = p; q != NULL; q = q->next, n++) {
        if (n == ETH_TX_DESC_CNT)
            return ERR_IF;
        buffers[n].buffer = q->payload;
        buffers[n].len = q->len;
        if (n > 0)
            buffers[n - 1].next = &buffers[n];
    }
    tx_config.Length = p->tot_len;
    tx_config.TxBuffer = buffers;
    tx_config.pData = p;

    pbuf_ref(p); /* given back in HAL_ETH_TxFreeCallback() */
    for (int i = 0; i < TX_TRIES; i++) {
        xSemaphoreTake(tx_lock, portMAX_DELAY);
        HAL_ETH_ReleaseTxPacket(&eth);
        bool ntp = is_ntp_request(p);
        const ETH_DMADescTypeDef *next = &tx_descriptors[eth.TxDescList.CurTxDesc];
        if (ntp && !(next->DESC0 & ETH_DMATXDESC_OWN))
            HAL_ETH_PTP_InsertTxTimestamp(&eth);
        bool sent = HAL_ETH_Transmit_IT(&eth, &tx_config) == HAL_OK;
        if (sent && ntp)
            ntp_frame = p;
        xSemaphoreGive(tx_lock);
        if (sent)
            return ERR_OK;
        vTaskDelay(1); /* all descriptors are in use */
    }
    pbuf_free(p);
    return ERR_IF;
}

/* -- link ----------------------------------------------------------------------------- */

static int32_t phy_init(void)
{
    HAL_ETH_SetMDIOClockRange(&eth);
    return 0;
}

static int32_t phy_deinit(void)
{
    return 0;
}

static int32_t phy_read(uint32_t address, uint32_t reg, uint32_t *value)
{
    return HAL_ETH_ReadPHYRegister(&eth, address, reg, value) == HAL_OK ? 0 : -1;
}

static int32_t phy_write(uint32_t address, uint32_t reg, uint32_t value)
{
    return HAL_ETH_WritePHYRegister(&eth, address, reg, value) == HAL_OK ? 0 : -1;
}

static int32_t phy_tick(void)
{
    return (int32_t)HAL_GetTick();
}

static void set_link(struct netif *netif, bool up, int32_t state)
{
    if (up) {
        ETH_MACConfigTypeDef config = {0};
        HAL_ETH_GetMACConfig(&eth, &config);
        config.Speed = state == LAN8742_STATUS_100MBITS_FULLDUPLEX
                               || state == LAN8742_STATUS_100MBITS_HALFDUPLEX
                           ? ETH_SPEED_100M
                           : ETH_SPEED_10M;
        config.DuplexMode = state == LAN8742_STATUS_100MBITS_FULLDUPLEX
                                    || state == LAN8742_STATUS_10MBITS_FULLDUPLEX
                                ? ETH_FULLDUPLEX_MODE
                                : ETH_HALFDUPLEX_MODE;
        HAL_ETH_SetMACConfig(&eth, &config);
        HAL_ETH_Start_IT(&eth);
    } else {
        HAL_ETH_Stop_IT(&eth);
    }
    LOCK_TCPIP_CORE();
    if (up)
        netif_set_link_up(netif);
    else
        netif_set_link_down(netif);
    UNLOCK_TCPIP_CORE();
}

/* On revision A chips the RMII interface can start out of step and then only receives
 * damaged frames. Selecting it again repairs that. */
static void repair_rmii(void)
{
    if (HAL_GetREVID() != FIRST_REVISION || ETH->MMCRGUFCR > 0 || ETH->MMCRFCECR <= 10)
        return;
    SYSCFG->PMC &= ~SYSCFG_PMC_MII_RMII_SEL;
    SYSCFG->PMC |= SYSCFG_PMC_MII_RMII_SEL;
    ETH->MMCCR |= ETH_MMCCR_CR;
}

static void ethernet_task(void *argument)
{
    struct netif *netif = argument;
    TickType_t last_check = 0;
    bool phy_ready = false;

    for (;;) {
        uint32_t events = 0;
        xTaskNotifyWait(0, UINT32_MAX, &events, pdMS_TO_TICKS(100));
        /* Sent frames first: the time stamp of a request has to be there before its reply. */
        xSemaphoreTake(tx_lock, portMAX_DELAY);
        HAL_ETH_ReleaseTxPacket(&eth);
        xSemaphoreGive(tx_lock);
        receive_all(netif);

        if (xTaskGetTickCount() - last_check < pdMS_TO_TICKS(100))
            continue;
        last_check = xTaskGetTickCount();
        if (!phy_ready) {
            phy_ready = LAN8742_Init(&phy) == LAN8742_STATUS_OK;
            continue;
        }
        int32_t state = LAN8742_GetLinkState(&phy);
        bool up = state == LAN8742_STATUS_100MBITS_FULLDUPLEX
                  || state == LAN8742_STATUS_100MBITS_HALFDUPLEX
                  || state == LAN8742_STATUS_10MBITS_FULLDUPLEX
                  || state == LAN8742_STATUS_10MBITS_HALFDUPLEX;
        if (up != (netif_is_link_up(netif) != 0))
            set_link(netif, up, state);
        repair_rmii();
    }
}

/* -- setup ---------------------------------------------------------------------------- */

void HAL_ETH_MspInit(ETH_HandleTypeDef *heth)
{
    (void)heth;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    GPIO_InitTypeDef pins = {.Mode = GPIO_MODE_AF_PP,
                             .Pull = GPIO_NOPULL,
                             .Speed = GPIO_SPEED_FREQ_VERY_HIGH,
                             .Alternate = GPIO_AF11_ETH};
    pins.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_7; /* REF_CLK, MDIO, CRS_DV */
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = GPIO_PIN_13; /* TXD1 */
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Pin = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5; /* MDC, RXD0, RXD1 */
    HAL_GPIO_Init(GPIOC, &pins);
    pins.Pin = GPIO_PIN_11 | GPIO_PIN_13; /* TX_EN, TXD0 */
    HAL_GPIO_Init(GPIOG, &pins);

    __HAL_RCC_ETH_CLK_ENABLE();
    HAL_NVIC_SetPriority(ETH_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(ETH_IRQn);
}

err_t ethernetif_init(struct netif *netif)
{
    netif->name[0] = 's';
    netif->name[1] = 't';
    netif->output = etharp_output;
    netif->linkoutput = transmit;
    netif->mtu = ETH_MAX_PAYLOAD;
    netif->hwaddr_len = ETH_HWADDR_LEN;
    memcpy(netif->hwaddr, mac, sizeof mac);
    netif->flags |= NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP;

    LWIP_MEMPOOL_INIT(RX_POOL);
    eth.Instance = ETH;
    eth.Init.MACAddr = mac;
    eth.Init.MediaInterface = HAL_ETH_RMII_MODE;
    eth.Init.RxDesc = rx_descriptors;
    eth.Init.TxDesc = tx_descriptors;
    eth.Init.RxBuffLen = ETH_RX_BUF_SIZE;
    if (HAL_ETH_Init(&eth) != HAL_OK)
        return ERR_IF;
    tx_config.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
    tx_config.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
    tx_config.CRCPadCtrl = ETH_CRC_PAD_INSERT;

    ptp_clock_start();
    eth.IsPtpConfigured = HAL_ETH_PTP_CONFIGURED; /* the HAL now handles the TX time stamps */

    static const lan8742_IOCtx_t io = {phy_init, phy_deinit, phy_write, phy_read, phy_tick};
    LAN8742_RegisterBusIO(&phy, (lan8742_IOCtx_t *)&io);
    tx_lock = xSemaphoreCreateMutex();
    if (tx_lock == NULL
        || xTaskCreate(ethernet_task, "ethernet", 512, netif, configMAX_PRIORITIES - 1, &eth_task)
               != pdPASS)
        return ERR_MEM;
    return ERR_OK;
}
