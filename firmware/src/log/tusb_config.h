/* TinyUSB 설정: CDC 하나(로그). pico-sdk 2.3.1 pico_stdio_usb/include/tusb_config.h를 본떴다.
 * pico_stdio_usb는 쓰지 않는다: 버퍼가 차면 출력이 PICO_STDIO_USB_STDOUT_TIMEOUT_US까지 막히고(stdio_usb.c 102–131행),
 * 자기 저우선 IRQ로 tud_task를 돌려 코어1 메인 루프와 경쟁하기 때문이다. 여기서는 코어1 메인 루프가 tud_task를 부른다. */
#ifndef CANE_TUSB_CONFIG_H
#define CANE_TUSB_CONFIG_H

#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE)
#define CFG_TUD_CDC (1)
#define CFG_TUD_MSC (0)
#define CFG_TUD_HID (0)
#define CFG_TUD_MIDI (0)
#define CFG_TUD_VENDOR (0)
/* 송신 FIFO를 크게: 로그 약 60 kB/s(명세 §10.3 IMU 52 kB/s + ToF·초음파). 전속 USB 벌크 64 B 패킷 */
#define CFG_TUD_CDC_RX_BUFSIZE (64)
#define CFG_TUD_CDC_TX_BUFSIZE (4096)
#define CFG_TUD_CDC_EP_BUFSIZE (64)

#endif
