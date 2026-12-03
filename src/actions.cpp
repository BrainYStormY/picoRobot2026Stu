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

#include "actions.h"

action_t action;

float sqr(float x)
{
  return x * x;
}

float sign(float x)
{
  if (x > 0) return 1;
  else if (x < 0) return -1;
  else return 0;
}

float dist(float x0, float y0, float x1, float y1)
{
  return sqrt(sqr(x1 - x0) + sqr(y1 - y0));
}

// Normalize angle to the range of [-π, π]
float normalize_angle(float angle)
{
  if (angle >= 0) {
    angle = fmod(angle + PI, TWO_PI);
    return angle - PI;
  } else {
    angle = fmod(-angle + PI, TWO_PI);
    return -(angle - PI);
  }
}


float dif_angle(float a0, float a1)
{
  return normalize_angle(normalize_angle(a0) - normalize_angle(a1));
}

float top_hat_squared(float w, float wo)
{
   float v = -(w - wo) * (w + wo) / sqr(wo); 
   if (v < 0) v =  0;

   return v;
}


action_t::action_t()
{
  Pf.x = 1;
  Pf.y = 0;
  thetaf = PI/2;

  e_theta_tresh = radians(2);
  e_xy_tresh = 0.02;

  C.x = 0;
  C.y = 0.5;
  Pi.x = 0;
  Pi.y = 0;
  v_nom = 0.1;
  radius = C.distance(Pi);//  dist(C.x, C.y, xi, yi);
  alpha = 4;
  
  ktrack = -0.1;
  wz = 4;
  w0 = 4;
  
  kset_theta = 3.0;
  ktheta = 5.0;
  kn = -50;

  dist_center_k = 1;
  dist_center_ref = 0.3;

  dist_right_k = 4;
  dist_right_ref = 0.3;

  dist_left_k = 4;
  dist_left_ref = 0.3;

}


void action_t::stop(void)
{
  robot.v_req = 0;
  robot.w_req = 0;
}


void action_t::set_theta(void)
{
  robot.v_req = 0;
  e_theta = dif_angle(thetaf, robot.thetae);
  if (fabs(e_theta) <  e_theta_tresh) {
    done = true;
    e_theta = 0;
  }
  robot.w_req = kset_theta * e_theta;
}


void action_t::goto_xy(void)
{
  e_xy = dist(Pf.x, Pf.y, robot.xe, robot.ye);
  
  // Write the correct formulas for v_req and w_req
  robot.v_req = 0;
  robot.w_req = 0;
  
  if (fabs(e_xy) < e_xy_tresh) {
    done = true;
    robot.v_req = 0;
    robot.w_req = 0;
  } 
}


void action_t::follow_line(void)
{
  e_xy = dist(Pf.x, Pf.y, robot.xe, robot.ye);

  // Write the correct formulas for v_req and w_req
  robot.v_req = 0;
  robot.w_req = 0;

  // stop conditions
  if (fabs(e_xy) < e_xy_tresh) {
    done = true;
    robot.v_req = 0;
    robot.w_req = 0;
  }  
}


void action_t::init_follow_circle(void)
{
  Vec2f CPi(Pi.x - C.x, Pi.y - C.y);
  Pf = C + CPi.getRotatedRad(alpha);
  radius = CPi.length();  // recover radius
}


void action_t::follow_circle(void)
{
  // Write the correct formulas for v_req and w_req
  robot.v_req = 0;
  robot.w_req = 0;   
}




void action_t::follow_track(void)
{
  // Important variables
  
  // robot.IRLine.found_center: boolean to indicate that the lline sensor has seen the track
  // if it is false the robot sensors are only seing white
  
  // robot.IRLine.pos_center: the estimated distance (in mm) from the center of the track to the center of the sensor
  // is is only valid if robot.IRLine.found_center is true 
  
  // ktrack: a gain that you can use to calculate the desired angular speed
  // w0, wz: some constants that you can use in your calculations

  // v_nom: the desired linear speed

  // You must set the values of:
  // robot.w_req: the desired angular speed in rad/s
  // robot.v_req: the desired linear speed in m/s (max value ~ 0.4 m/s)

  if (robot.IRLine.found_center) {
    robot.w_req = ktrack * robot.IRLine.pos_center;
    robot.v_req = v_nom * top_hat_squared(robot.w_req, wz);

  } else {
    // Stop and rotate to find the line again
    robot.w_req = wz * sign(robot.w_req);
    robot.v_req = 0;
  }

}


void action_t::follow_track_right(void)
{
  robot.w_req = ktrack * robot.IRLine.pos_right;
  robot.v_req = v_nom;
}


void action_t::follow_track_left(void)
{
  robot.w_req = ktrack * robot.IRLine.pos_left;
  robot.v_req = v_nom;
}


void action_t::follow_wall_right(void)
{
  robot.w_req = dist_right_k * (dist_right_ref - robot.tof_dist_right);
  robot.v_req = v_nom * top_hat_squared(robot.w_req, wz);
}


void action_t::follow_wall_left(void)
{
  robot.w_req = 0;
  robot.v_req = v_nom;
}


void action_t::do_action(void)
{
  switch(act_action) {
    case as_stop: stop(); break;
    case as_set_theta: set_theta(); break;
    case as_goto_xy: goto_xy(); break;
    case as_follow_line: follow_line(); break;
    case as_follow_circle: follow_circle(); break;
    
    case as_follow_track: follow_track(); break;
    case as_follow_track_left: follow_track_left(); break;
    case as_follow_track_right: follow_track_right(); break;
    
    case as_follow_wall_right: follow_wall_right(); break;
    case as_follow_wall_left: follow_wall_left(); break;
  }
}
