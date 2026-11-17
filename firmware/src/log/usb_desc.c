/* USB 기술자: CDC 하나. pico-sdk 2.3.1 pico_stdio_usb/stdio_usb_descriptors.c의 기본 기술자를 본떴다
 * (VID 0x2E8A, bcdUSB 0x0200, IAD, CDC 끝점 0x81·0x02·0x82). PID는 SDK CDC용 0x0009를 그대로 쓴다(RP2350).
 * 1200 bps로 포트를 열면 BOOTSEL로 재부팅한다(SDK stdio_usb의 관례와 같음, 펌웨어 올리기 편의).
 * 일련번호는 고정 문자열이다. RP2350의 pico_unique_id는 플래시 명령을 쓰지 않고 ROM get_sys_info(SYS_INFO_CHIP_INFO)로 읽는다
 * (pico-sdk 2.3.1 pico_unique_id/unique_id.c. 플래시 경로는 RP2040뿐). 고유 번호가 필요해지면 써도 된다. */
#include "pico/bootrom.h"
#include "tusb.h"

#define USBD_VID 0x2E8A
#define USBD_PID 0x0009
#define USBD_DESC_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
#define USBD_ITF_CDC 0
#define USBD_ITF_MAX 2
#define USBD_CDC_EP_CMD 0x81
#define USBD_CDC_EP_OUT 0x02
#define USBD_CDC_EP_IN 0x82
#define USBD_CDC_CMD_MAX_SIZE 8
#define USBD_CDC_IN_OUT_MAX_SIZE 64
#define USBD_MAX_POWER_MA 250
#define USBD_STR_MANUF 1
#define USBD_STR_PRODUCT 2
#define USBD_STR_SERIAL 3
#define USBD_STR_CDC 4
#define USBD_DESC_STR_MAX 20
#define BOOTSEL_BAUD 1200

static const tusb_desc_device_t s_dev = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USBD_VID,
    .idProduct = USBD_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = USBD_STR_MANUF,
    .iProduct = USBD_STR_PRODUCT,
    .iSerialNumber = USBD_STR_SERIAL,
    .bNumConfigurations = 1,
};

static const uint8_t s_cfg[USBD_DESC_LEN] = {
    TUD_CONFIG_DESCRIPTOR(1, USBD_ITF_MAX, 0, USBD_DESC_LEN, 0, USBD_MAX_POWER_MA),
    TUD_CDC_DESCRIPTOR(USBD_ITF_CDC, USBD_STR_CDC, USBD_CDC_EP_CMD, USBD_CDC_CMD_MAX_SIZE, USBD_CDC_EP_OUT,
                       USBD_CDC_EP_IN, USBD_CDC_IN_OUT_MAX_SIZE),
};

static const char *const s_str[] = {
    [USBD_STR_MANUF] = "cane",
    [USBD_STR_PRODUCT] = "cane S1 log",
    [USBD_STR_SERIAL] = "S1",
    [USBD_STR_CDC] = "cane log",
};

const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&s_dev; }

const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return s_cfg;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t d[USBD_DESC_STR_MAX];
    uint8_t len;
    if (index == 0) {
        d[1] = 0x0409;
        len = 1;
    } else {
        if (index >= sizeof s_str / sizeof s_str[0] || !s_str[index]) return NULL;
        const char *s = s_str[index];
        for (len = 0; len < USBD_DESC_STR_MAX - 1 && s[len]; ++len) d[1 + len] = (uint16_t)s[len];
    }
    d[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * len + 2));
    return d;
}

void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding) {
    (void)itf;
    if (coding->bit_rate == BOOTSEL_BAUD) reset_usb_boot(0, 0);
}
