/*
 * protocol.h
 *
 *  Created on: 25 груд. 2026 р.
 *      Author: pavelsobchenko
 */

#ifndef SRC_PROTOCOL_PROTOCOL_H_
#define SRC_PROTOCOL_PROTOCOL_H_

#include <stdint.h>

#define REQ_MAGIC 0xAA
#define REPLY_MAGIC 0x55

typedef enum {
	CMD_GET_ALL,
	CMD_GET_LAST
} CmdType;
typedef enum {
	ST_OK,
	ST_BAD_REQUEST,
	ST_UNKNOWN_CMD
} StatusType;

typedef struct {
	uint8_t  magic;
	uint8_t cmd;
	uint8_t count;
	uint8_t checksum;
} Request;

typedef struct {
	uint8_t magic;
	uint8_t status;
	uint8_t count;
	uint8_t data_checksum;
	uint8_t checksum;
} ReplyHeader;

typedef struct {
	uint32_t time_ms;
	int16_t temperature;
	float voltage;
} Record;


uint8_t checksum(const void *data, uint32_t len);
#endif /* SRC_PROTOCOL_PROTOCOL_H_ */
