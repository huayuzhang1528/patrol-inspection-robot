#include "node.h"

#include <stdlib.h>

#include "FreeRTOS.h"
#include "clock_sync.h"
#include "config.h"
#include "ethernetif.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"
#include "ntp.h"
#include "ptp_clock.h"
#include "queue.h"
#include "sensor_packet.h"
#include "task.h"

typedef struct {
    ntp_reply_t reply;
    int64_t hw_t4, sw_t4;
    ntp_status_t status;
    bool has_hw_t4;
} received_reply_t;

/* What the clock task tells the sensor task. */
typedef struct {
    bool synced;
    int32_t hw_offset_ns, sw_offset_ns, rate_ppb;
    uint32_t delay_ns;
} clock_state_t;

static struct netif board_netif;
static ip_addr_t computer;
static struct udp_pcb *ntp_socket, *sensor_socket;
static QueueHandle_t replies; /* from the lwIP task to the clock task */
static uint32_t node_boot_id;

static volatile uint64_t cookie; /* of the request that waits for a reply */
static clock_state_t clock_state;

static int32_t to_int32(int64_t x)
{
    return x > INT32_MAX ? INT32_MAX : x < INT32_MIN ? INT32_MIN : (int32_t)x;
}

/* -- clock ---------------------------------------------------------------------------- */

/* Called by lwIP for every packet on the NTP socket. */
static void on_ntp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *from,
                          u16_t port)
{
    received_reply_t r = {0};
    uint8_t packet[NTP_PACKET_SIZE];
    (void)arg;
    (void)pcb;

    r.sw_t4 = ptp_clock_now_ns();
    r.has_hw_t4 = ethernetif_rx_time(p, &r.hw_t4);
    uint16_t size = pbuf_copy_partial(p, packet, sizeof packet, 0);
    pbuf_free(p);
    if (cookie == 0 || !ip_addr_cmp(from, &computer) || port != TIME_PORT)
        return;
    r.status = ntp_read_reply(packet, size, cookie, &r.reply);
    if (r.status != NTP_NOT_MINE && r.status != NTP_BAD_PACKET) {
        cookie = 0; /* a second copy of the reply is ignored */
        xQueueOverwrite(replies, &r);
    }
}

static bool send_udp(struct udp_pcb *socket, const void *data, uint16_t size, uint16_t port)
{
    bool sent = false;
    LOCK_TCPIP_CORE();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, size, PBUF_RAM);
    if (p != NULL) {
        pbuf_take(p, data, size);
        sent = udp_sendto(socket, p, &computer, port) == ERR_OK;
        pbuf_free(p);
    }
    UNLOCK_TCPIP_CORE();
    return sent;
}

static uint64_t random_cookie(void)
{
    uint64_t value = 0;
    for (int i = 0; i < 5; i++)
        value = value << 15 ^ (uint64_t)rand();
    return value | 1; /* 0 means that no request is waiting */
}

/* One NTP exchange. Gives the offset and delay from both kinds of time stamps. */
static bool exchange(clock_sample_t *hw, clock_sample_t *sw)
{
    uint8_t request[NTP_PACKET_SIZE];
    received_reply_t r;
    int64_t hw_t1, sw_t1;

    xQueueReset(replies);
    ethernetif_take_ntp_tx_time(&hw_t1); /* drop a late one from the last exchange */
    uint64_t c = random_cookie();
    ntp_write_request(request, c);
    taskENTER_CRITICAL();
    cookie = c;
    taskEXIT_CRITICAL();

    sw_t1 = ptp_clock_now_ns();
    if (!send_udp(ntp_socket, request, sizeof request, TIME_PORT)
        || xQueueReceive(replies, &r, pdMS_TO_TICKS(NTP_TIMEOUT_MS)) != pdPASS
        || r.status != NTP_OK || !r.has_hw_t4 || !ethernetif_take_ntp_tx_time(&hw_t1))
        return false;
    *hw = clock_sample(hw_t1, r.reply.receive_ns, r.reply.transmit_ns, r.hw_t4);
    *sw = clock_sample(sw_t1, r.reply.receive_ns, r.reply.transmit_ns, r.sw_t4);
    return true;
}

static void clock_task(void *argument)
{
    clock_sync_t sync;
    TickType_t last = xTaskGetTickCount();
    (void)argument;
    clock_sync_init(&sync);

    for (;;) {
        clock_sample_t hw, sw;
        clock_state_t next = clock_state;
        if (exchange(&hw, &sw)) {
            TickType_t now = xTaskGetTickCount();
            double interval_s = (double)(now - last) / configTICK_RATE_HZ;
            last = now;
            clock_command_t c = clock_sync_update(&sync, hw, interval_s);
            if (c.action != CLOCK_KEEP) {
                ptp_clock_set_rate(c.rate_ppb);
                next.rate_ppb = c.rate_ppb;
            }
            if (c.action == CLOCK_STEP)
                ptp_clock_step(c.step_ns);
            next.hw_offset_ns = to_int32(hw.offset_ns);
            next.sw_offset_ns = to_int32(sw.offset_ns);
            next.delay_ns = hw.delay_ns < 0 ? 0 : (uint32_t)to_int32(hw.delay_ns);
        } else {
            clock_sync_missed(&sync);
        }
        next.synced = sync.synced;
        taskENTER_CRITICAL();
        clock_state = next;
        taskEXIT_CRITICAL();
        vTaskDelay(pdMS_TO_TICKS(clock_sync_interval_ms(&sync, NTP_INTERVAL_MS)));
    }
}

/* -- sensor --------------------------------------------------------------------------- */

static void sensor_task(void *argument)
{
    uint8_t bytes[SENSOR_PACKET_SIZE];
    TickType_t wake = xTaskGetTickCount();
    (void)argument;

    for (uint32_t sequence = 0;; sequence++) {
        sensor_packet_t packet = {.sequence = sequence, .boot_id = node_boot_id};
        /* The sensor measures during the call, so its time is the middle of it. */
        int64_t before = ptp_clock_now_ns();
        if (board_read_sensor(&packet.temperature_centi, &packet.humidity_centi))
            packet.flags |= SENSOR_FLAG_READING;
        packet.time_ns = before + (ptp_clock_now_ns() - before) / 2;

        taskENTER_CRITICAL();
        clock_state_t c = clock_state;
        taskEXIT_CRITICAL();
        if (c.synced)
            packet.flags |= SENSOR_FLAG_SYNCED;
        packet.hw_offset_ns = c.hw_offset_ns;
        packet.sw_offset_ns = c.sw_offset_ns;
        packet.delay_ns = c.delay_ns;
        packet.rate_ppb = c.rate_ppb;

        sensor_packet_write(bytes, &packet);
        bool sent = netif_is_link_up(&board_netif)
                    && send_udp(sensor_socket, bytes, sizeof bytes, SENSOR_PORT);
        board_show(c.synced, sent);
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(SENSOR_INTERVAL_MS));
    }
}

/* -- start ---------------------------------------------------------------------------- */

/* Runs in the lwIP task as soon as that is ready. */
static void on_lwip_ready(void *argument)
{
    ip4_addr_t ip, mask, gateway;
    (void)argument;
    ip4addr_aton(BOARD_IP, &ip);
    ip4addr_aton(NETMASK, &mask);
    ip4addr_aton(COMPUTER_IP, &gateway);
    ipaddr_aton(COMPUTER_IP, &computer);

    LWIP_ASSERT("network interface",
                netif_add(&board_netif, &ip, &mask, &gateway, NULL, ethernetif_init, tcpip_input));
    netif_set_default(&board_netif);
    netif_set_up(&board_netif);

    ntp_socket = udp_new();
    sensor_socket = udp_new();
    LWIP_ASSERT("sockets", ntp_socket != NULL && sensor_socket != NULL);
    udp_bind(ntp_socket, IP_ADDR_ANY, 0);
    udp_recv(ntp_socket, on_ntp_packet, NULL);

    BaseType_t ok = xTaskCreate(clock_task, "clock", 512, NULL, 4, NULL);
    ok &= xTaskCreate(sensor_task, "sensor", 512, NULL, 2, NULL);
    LWIP_ASSERT("tasks", ok == pdPASS);
}

void node_start(uint32_t boot_id)
{
    node_boot_id = boot_id;
    srand(boot_id);
    replies = xQueueCreate(1, sizeof(received_reply_t));
    configASSERT(replies != NULL);
    tcpip_init(on_lwip_ready, NULL);
}
