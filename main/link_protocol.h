#pragma once

/* Wire contract shared with STM32 HARDWARE/LINK/link.h. */
#define LINK_SOF1 0xAAu
#define LINK_SOF2 0x55u
#define LINK_BAUD 1500000u
#define LINK_MAX_PAYLOAD 12288u

#define LINK_T_VIDEO 0x01u
#define LINK_T_AUDIO_UP 0x02u
#define LINK_T_AUDIO_DOWN 0x03u
#define LINK_T_CMD 0x04u
#define LINK_T_EVENT 0x05u

#define LINK_C_INTERCOM_ON 0x01u
#define LINK_C_INTERCOM_OFF 0x02u
#define LINK_C_MIC_LOOP_ON 0x03u
#define LINK_C_MIC_LOOP_OFF 0x04u
#define LINK_C_SNAP 0x05u
#define LINK_C_STREAM_STATE 0x06u
#define LINK_C_LED_ON 0x07u
#define LINK_C_LED_OFF 0x08u
#define LINK_C_PING 0x09u

#define LINK_E_PIR 0x01u
#define LINK_E_BOOT 0x02u
#define LINK_E_HB 0x03u
