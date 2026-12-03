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

#ifndef lidar_delta_2a_H
#define lidar_delta_2a_H

#include "Arduino.h"

//#include <VectorXf.h>

enum delta_2a_state_t {
    ST_WAIT_HEADER,
    ST_LEN_HI,
    ST_LEN_LO,
    ST_PAYLOAD,
    ST_CKSUM_HI,
    ST_CKSUM_LO
};

#define DELTA2A_MAX_FRAME 256
#define DELTA2A_MAX_RAYS 512

struct lidar_ray_t{
  float angle, dist;
};

class lidar_delta_2a_t
{
  public:
    lidar_ray_t rays[DELTA2A_MAX_RAYS];
    int ray_idx, ray_count; 

    uint8_t frame[DELTA2A_MAX_FRAME];
    int lenght; 

    uint8_t rpm;
    float start_angle, step_angle;

    int debug_level;

    delta_2a_state_t state;
    uint16_t frame_lenght;  // expected length (no checksum)
    uint16_t index;         // bytes collected so far
    uint16_t checksum;      // running checksum
    uint16_t recv_checksum; // checksum from stream

    // Frame protocol
    uint8_t header; // Should be 0xAA
    //uint16_t frame_lenght; // first is the High Byte
    //uint8_t protocol_version; // Zero
    //uint8_t frame_type; // Should be 0x61
    //uint8_t command; // 0xAD or 0xAE
    //uint16_t parameter_lenght; // first is the High Byte

    uint16_t check_code; 

    uint16_t sample_count;
    uint32_t sweep_count;
    float sweep_age;
    bool to_send;

    // Motor Control
    float mot_u;
    float mot_delta_u, max_mot_u, min_mot_u;
    int mot_PWM;
    int sweep_done;
    int ref_rays_count;

    lidar_delta_2a_t();
    
    bool parser_feed(uint8_t byte);
    void handle_frame(void);
    void handle_scan(void);

    void update_motor_u(void);  
};


extern lidar_delta_2a_t lidar_delta_2a;

#endif // #define lidar_delta_2a_H

