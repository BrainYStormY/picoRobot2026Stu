/* Copyright (c) 2025  Paulo Costa
   All rights reserved.

   Redistribution and use in source and binary forms, with or without
   modification, are permitted provided that the following conditions are met:

   * Redistributions of source code must retain the above copyright
     notice, this list of conditions and the following disclaimer.
   * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in
     the documentation and/or other materials provided with the
     distribution.
   * Neither the name of the copyright holders nor the names of
     contributors may be used to endorse or promote products derived
     from this software without specific prior written permission.

  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
  POSSIBILITY OF SUCH DAMAGE. */
#include "lidar_delta_2a.h"

lidar_delta_2a_t lidar_delta_2a;



lidar_delta_2a_t::lidar_delta_2a_t()
{
  memset(frame, 0, sizeof(frame));
  state = ST_WAIT_HEADER;
  debug_level = 0;
  sweep_age = 1000;

  ref_rays_count = 368;
  mot_u = 3.5;
  mot_delta_u = 0.01;
  sweep_done = 0;
  max_mot_u = 4.0;
  min_mot_u = 3.0;
}

bool lidar_delta_2a_t::parser_feed(uint8_t byte)
{
    switch (state) {

    case ST_WAIT_HEADER:
        if (byte == 0xAA) {
            frame[0] = byte;
            index = 1;
            checksum = byte;
            state = ST_LEN_HI;
            //Serial.print(byte, HEX);
        }
        break;

    case ST_LEN_HI:
        lenght = ((uint16_t)byte << 8);
        frame[index++] = byte;
        checksum += byte;
        state = ST_LEN_LO;
        break;

    case ST_LEN_LO:
        lenght |= byte;
        frame[index++] = byte;
        checksum += byte;

        // sanity check
        if (lenght < 5 || lenght > DELTA2A_MAX_FRAME) {
            state = ST_WAIT_HEADER;
        } else {
            state = ST_PAYLOAD;
        }
        //Serial.print(" lenght: ");
        //Serial.print(lenght);
        break;

    case ST_PAYLOAD:
        frame[index++] = byte;
        checksum += byte;

        if (index == lenght) {
            state = ST_CKSUM_HI;
        }
        break;

    case ST_CKSUM_HI:
        recv_checksum = ((uint16_t)byte << 8);
        state = ST_CKSUM_LO;
        break;

    case ST_CKSUM_LO:
        recv_checksum |= byte;

        if (checksum == recv_checksum) {
            frame_lenght = lenght;
            state = ST_WAIT_HEADER;
            return true;   // complete valid frame
        }

        // checksum failed -> resync
        state = ST_WAIT_HEADER;
        break;
    }

    return false;
}


#include <math.h>

void lidar_delta_2a_t::handle_frame(void)
{
    const uint8_t *buf = frame;

    // ---- basic validation ----
    uint8_t command = buf[5];
    if (command == 0xAE) { // Device Health
      
      rpm = buf[8];
      if (debug_level > 0) {
        Serial.print(" rpme: ");
        Serial.print(rpm);
      }

    } else if (command != 0xAD) // The other possible command -> Measurement Information
        return;
    
    // Now it is the "Measurement Information" command
    uint16_t param_len = (buf[6] << 8) | buf[7];
    const uint8_t *payload = &buf[8];

    if (param_len < 5)
        return;

    // header fields
    rpm = payload[0];
    if (debug_level > 0) {
      Serial.print(" rpm: ");
      Serial.print(rpm);
    }
    uint16_t offset_angle = ((uint16_t)payload[1] << 8) | payload[2];

    uint16_t start_angle_raw =
        ((uint16_t)payload[3] << 8) | payload[4];

    start_angle = start_angle_raw * 0.01f;  // degrees

    if (debug_level > 0) {
      Serial.print(" start_angle: ");
      Serial.print(start_angle);
    }

    // number of samples
    uint16_t sample_bytes = param_len - 5;
    //uint16_t 
    sample_count = sample_bytes / 3;

    step_angle = 22.5 / sample_count;

    if (debug_level > 0) {
      Serial.print(" step_angle: ");
      Serial.print(step_angle);
 
      Serial.print(" count: ");
      Serial.print(sample_count);

      Serial.print(" ray count: ");
      Serial.print(ray_count);
      Serial.println();
    }

    const uint8_t *s = &payload[5];

    for (uint16_t i = 0; i < sample_count; i++) {

        uint8_t quality = s[0];
        uint16_t dist_raw = ((uint16_t)s[1] << 8) | s[2];

        float distance_mm = (float)dist_raw * 0.25;

        float angle = start_angle + (i * step_angle);

        // normalize to [0, 360)
        if (angle >= 360.0f) angle -= 360.0f;

        //on_lidar_point(angle, distance_mm, quality);
        if (i == 0 && start_angle_raw == 0) { // if we are starting a new frame we should process the previous one.
          ray_count = ray_idx;
          handle_scan();
          ray_idx = 0;
        }
        if (ray_idx < DELTA2A_MAX_RAYS) {
          rays[ray_idx].angle = radians(angle);
          rays[ray_idx].dist = distance_mm;
          ray_idx++;
        } 

        s += 3;
    }
}

void lidar_delta_2a_t::handle_scan(void)
{
  to_send = true;
  sweep_done++;
  sweep_age = 0;
}

void lidar_delta_2a_t::update_motor_u(void)
{
  // Very slow integrative controller with dead zone
  if (ray_count > ref_rays_count) mot_u += mot_delta_u;
  else if (ray_count < ref_rays_count) mot_u -= mot_delta_u;
  // If ray_count == ref_rays_count -> no change

  // Do not go out of strict voltage bounds
  if (mot_u > max_mot_u) mot_u = max_mot_u;
  if (mot_u < min_mot_u) mot_u = min_mot_u;
}