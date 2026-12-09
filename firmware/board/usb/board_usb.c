#include "board_usb.h"

#include "usbd_cdc.h"
#include "usbd_core.h"
#include "usbd_desc.h"

#define TX_PACKET_SIZE 256u

/* USB sınıfının tek bellek isteği; yığın (heap) kullanılmaz. */
void *board_usb_static_alloc(unsigned int size)
{
    static uint32_t storage[(sizeof(USBD_CDC_HandleTypeDef) + 3u) / 4u];
    return size <= sizeof(storage) ? storage : NULL;
}

static USBD_HandleTypeDef usb_device;
static byte_ring_t rx_ring;
static uint8_t rx_packet[CDC_DATA_FS_OUT_PACKET_SIZE];
static uint8_t tx_packet[TX_PACKET_SIZE];
static USBD_CDC_LineCodingTypeDef line_coding = {115200u, 0u, 0u, 8u};

static int8_t cdc_init(void)
{
    USBD_CDC_SetTxBuffer(&usb_device, tx_packet, 0);
    USBD_CDC_SetRxBuffer(&usb_device, rx_packet);
    return USBD_OK;
}

static int8_t cdc_deinit(void)
{
    return USBD_OK;
}

/* Sanal port olduğu için baud hızının anlamı yoktur; yalnızca istenen değer saklanır. */
static int8_t cdc_control(uint8_t cmd, uint8_t *buffer, uint16_t length)
{
    (void)length;
    if (cmd == CDC_SET_LINE_CODING) {
        line_coding.bitrate = (uint32_t)(buffer[0] | (buffer[1] << 8) | (buffer[2] << 16) |
                                         ((uint32_t)buffer[3] << 24));
        line_coding.format = buffer[4];
        line_coding.paritytype = buffer[5];
        line_coding.datatype = buffer[6];
    } else if (cmd == CDC_GET_LINE_CODING) {
        buffer[0] = (uint8_t)line_coding.bitrate;
        buffer[1] = (uint8_t)(line_coding.bitrate >> 8);
        buffer[2] = (uint8_t)(line_coding.bitrate >> 16);
        buffer[3] = (uint8_t)(line_coding.bitrate >> 24);
        buffer[4] = line_coding.format;
        buffer[5] = line_coding.paritytype;
        buffer[6] = line_coding.datatype;
    }
    return USBD_OK;
}

/* USB kesmesinde çalışır. */
static int8_t cdc_receive(uint8_t *buffer, uint32_t *length)
{
    byte_ring_write(&rx_ring, buffer, *length);
    USBD_CDC_SetRxBuffer(&usb_device, rx_packet);
    USBD_CDC_ReceivePacket(&usb_device);
    return USBD_OK;
}

static int8_t cdc_transmit_complete(uint8_t *buffer, uint32_t *length, uint8_t endpoint)
{
    (void)buffer;
    (void)length;
    (void)endpoint;
    return USBD_OK;
}

static USBD_CDC_ItfTypeDef cdc_interface = {
    cdc_init, cdc_deinit, cdc_control, cdc_receive, cdc_transmit_complete,
};

void board_usb_init(void)
{
    byte_ring_init(&rx_ring);
    USBD_Init(&usb_device, &VCP_Desc, 0);
    USBD_RegisterClass(&usb_device, USBD_CDC_CLASS);
    USBD_CDC_RegisterInterface(&usb_device, &cdc_interface);
    USBD_Start(&usb_device);
}

bool board_usb_connected(void)
{
    return usb_device.dev_state == USBD_STATE_CONFIGURED;
}

size_t board_usb_read(uint8_t *out, size_t capacity)
{
    return byte_ring_read(&rx_ring, out, capacity);
}

void board_usb_service(byte_ring_t *tx)
{
    const USBD_CDC_HandleTypeDef *cdc;

    if (usb_device.dev_state != USBD_STATE_CONFIGURED || byte_ring_used(tx) == 0u) {
        return;
    }
    cdc = (const USBD_CDC_HandleTypeDef *)usb_device.pClassData;
    if (cdc == NULL || cdc->TxState != 0u) {
        return;
    }
    const size_t count = byte_ring_read(tx, tx_packet, TX_PACKET_SIZE);
    USBD_CDC_SetTxBuffer(&usb_device, tx_packet, (uint32_t)count);
    USBD_CDC_TransmitPacket(&usb_device);
}
