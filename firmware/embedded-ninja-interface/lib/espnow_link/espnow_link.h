#pragma once
#include <Arduino.h>
#include "protocol.h"

// p2p esp-now link that carries whole protocol frames (cobs + 0x00), one frame per packet.
// unicast to a single peer, so every packet gets the radio ack and retries
void link_begin(const uint8_t peer_mac[6], uint8_t channel);
void link_send(const uint8_t *frame, uint8_t len);   // frame including the final 0x00

// bytes from a serial port -> frames over esp-now. call it often
void link_from_stream(Stream &in);
// packets received over esp-now -> serial port. call it often
void link_to_stream(Stream &out);

uint32_t link_send_fails();   // packets the peer did not ack (debug)
uint32_t link_send_count();   // packets sent to the peer (debug)
// frames received over esp-now and written out, by protocol type (byte after the cobs code)
uint32_t link_rx_count(uint8_t type);
// last STATUS of the teensy that went through link_to_stream. false if none yet
bool link_last_status(StatusMsg &m);
