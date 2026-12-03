/* Copyright (c) 2019  Paulo Costa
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

#include "IRLine.h"
#include "Arduino.h"

IRLine_t::IRLine_t()
{
  sensor_count = 5;
  sensor_dist = 16.0; // mm
  IR_WaterLevel = 0.05;
  line_width = 0;
  IR_tresh = 0.4;
  last_black_time = millis();
}


void IRLine_t::calcLastBlackTime(void)
{
  int i;
  seing_line = false;
  
  // Update the last time it has seen a black line
  for(i = 0; i < sensor_count; i++) {
    if (IR_values[i] > IR_tresh) {
      last_black_timer.start();
      seing_line = true;
    }
  }
}



void IRLine_t::calcIRLineEdgeLeft(void)
{
  found_left = false;

  // place the code here that if the line is seen:
  // calcs pos_left as the position of the left edge of the black line
  // found_left is set to true
  //...

}


void IRLine_t::calcIRLineEdgeRight(void)
{
  found_right = false;

  // place the code here that if the line is seen:
  // calcs pos_right as the position of the right edge of the black line
  // found_right is set to true
  //...

}


void IRLine_t::calcIRLineCenter(void)
{
  found_center = false;
 
  // place the code here that if the line is seen:
  // calcs pos_center as the center of the black line
  // found_center is set to true
  //...

}


