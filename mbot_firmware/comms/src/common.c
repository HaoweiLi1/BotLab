// The frame carries separate checksums for the payload length and the topic plus payload.
#include <comms/common.h>

uint8_t checksum(uint8_t* addends, int len) {
    int sum = 0;
    for (int i = 0; i < len; i++) {
        sum += addends[i];
    }
    return 255 - ((sum) % 256);
}

int32_t bytes_to_int32(uint8_t bytes[4]) {
    return (int32_t)(bytes[0] << 24 | bytes[1] << 16 | bytes[2] << 8 | bytes[3]);
}

uint8_t* int32_to_bytes(int32_t i32t) {
    static uint8_t bytes[4];
    bytes[3] = (uint8_t)(i32t);
    bytes[2] = (uint8_t)(i32t >> 8);
    bytes[1] = (uint8_t)(i32t >> 16);
    bytes[0] = (uint8_t)(i32t >> 24);
    return bytes;
}

int decode_rospkt(uint8_t* ROSPKT, int rospkt_len, uint16_t* TOPIC, uint8_t* MSG, int msg_len) {
    if (rospkt_len != msg_len + ROS_PKG_LENGTH) {
        fprintf(
            stderr,
            "Error: decode_rospkt: The length of the ROSPKT array does not match the length of the MSG array plus packaging.\n");
        return -1;
    }

    if (ROSPKT[0] != SYNC_FLAG) {
        fprintf(stderr, "Error: SYNC flag does not lead message.\n");
        return -1;
    }

    if (ROSPKT[1] != VERSION_FLAG) {
        fprintf(stderr, "Error: Version flag is incompatible.\n");
        return -1;
    }

    uint8_t cs1_addends[2] = {ROSPKT[2], ROSPKT[3]};
    if (ROSPKT[4] != checksum(cs1_addends, 2)) {
        fprintf(stderr, "Error: Checksum over message length failed.\n");
        return -1;
    }

    uint8_t cs2_addends[msg_len + 2];
    cs2_addends[0] = ROSPKT[5];
    cs2_addends[1] = ROSPKT[6];
    for (int i = 0; i < msg_len; i++) {
        cs2_addends[i + 2] = ROSPKT[i + 7];
    }
    if (ROSPKT[rospkt_len - 1] != checksum(cs2_addends, msg_len + 2)) {
        fprintf(stderr, "Error: Checksum over message topic and content failed.\n");
        return -1;
    }

    for (int i = 0; i < msg_len; i++) {
        MSG[i] = ROSPKT[i + 7];
    }
    *TOPIC = (uint16_t)(ROSPKT[5] + (ROSPKT[6] * 255));

    return 0;
}

int encode_msg(uint8_t* MSG, int msg_len, uint16_t TOPIC, uint8_t* ROSPKT, int rospkt_len) {
    if (msg_len + ROS_PKG_LENGTH != rospkt_len) {
        printf(
            "Error: The length of the ROSPKT array does not match the length of the MSG array plus packaging.\n");
        return 0;
    }

    ROSPKT[0] = SYNC_FLAG;
    ROSPKT[1] = VERSION_FLAG;
    ROSPKT[2] = (uint8_t)(msg_len % 255);
    ROSPKT[3] = (uint8_t)(msg_len >> 8);

    uint8_t cs1_addends[2] = {ROSPKT[2], ROSPKT[3]};
    ROSPKT[4] = checksum(cs1_addends, 2);
    ROSPKT[5] = (uint8_t)(TOPIC % 255);
    ROSPKT[6] = (uint8_t)(TOPIC >> 8);

    for (int i = 0; i < msg_len; i++) {
        ROSPKT[i + 7] = MSG[i];
    }

    uint8_t cs2_addends[msg_len + 2];
    cs2_addends[0] = ROSPKT[5];
    cs2_addends[1] = ROSPKT[6];
    for (int i = 0; i < msg_len; i++) {
        cs2_addends[i + 2] = MSG[i];
    }

    ROSPKT[rospkt_len - 1] = checksum(cs2_addends, msg_len + 2);

    return 1;
}
