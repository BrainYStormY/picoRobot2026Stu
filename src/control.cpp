#include <Arduino.h>
#include "robot.h"
#include "sec_timer.h"
#include "state_machines.h"
#include "actions.h"
#include "lidar_delta_2a.h"

#include <WiFi.h>

float clamp(float val, float minVal, float maxVal) 
{
  if (val < minVal) return minVal;
  if (val > maxVal) return maxVal;
  return val;
}

class LED_fsm_t: public state_machine_t
{
  virtual void next_state_rules(void) 
  {
    // Rules for the state evolution
     if(state == 0 && tis > 0.1 * rate) {
      set_next_state(1);

    } else if (state == 1 && tis > 0.2 * rate) {
      set_next_state(2);

    } else if(state == 2 && tis > 0.2 * rate) {
      set_next_state(3);

    } else if(state == 3 && tis > 0.5 * rate) {
      set_next_state(0);
    }
  };


  virtual void state_actions_rules(void)
  {
    // Actions in each state
    if (state == 0) {        // LED on
      robot.led = 1;

    } else if (state == 1) { // LED off
      robot.led = 0;

    } else if (state == 2) { // LED on 
      robot.led = 1;
    
    } else if (state == 3) { // LED off
      robot.led = 0;
    }      
  };  
  public:
  float rate = 1;
};

LED_fsm_t LED_fsm;


static float seconds(void)
{
  return 1e-3 * millis();
}

class main_fsm_t: public state_machine_t
{
  virtual void next_state_rules(void) 
  {
    // Rules for the state evolution

  };


  virtual void state_actions_rules(void)
  {
 // Actions in each state
    if (state == as_stop) {   // Robot Stoped           
      robot.control_mode = cm_kinematics; 
      robot.solenoid_PWM = 0;
      robot.setRobotVW(0, 0);

    } else if (state == as_set_theta) {  // action set_theta
      action.set_theta();
    
    } else if (state == as_goto_xy) {  // action goto_xy
      action.goto_xy();

    } else if (state == as_follow_line) {  // action follow_line
      action.follow_line();

    } else if (state == as_follow_circle) {  // action follow_circle
      if (actions_count == 0) { // this initialization is necessary to calc the Radius and Pf only once.
        action.init_follow_circle();
      }
      action.follow_circle();

    } else if (state == as_follow_track) {  // action follow_track
      action.follow_track();

    } else if (state == as_follow_wall_right) {  // action follow_wall_right
      action.follow_wall_right();

    } else if (state == as_follow_wall_left) {  // action follow_wall_left
      action.follow_wall_left();

    } else if (state == 100) {  // Another way to stop the robot
      robot.control_mode = cm_kinematics;
      robot.v_req = 0;
      robot.w_req = 0;

    } else if (state == 101) {  // Use v_req and w_req that can be set from remote commands but stop after _timeout_ seconds
      robot.control_mode = cm_kinematics;
      if (robot.timeout != 0 && robot.vw_timer.past(robot.timeout)) {
        robot.v_req = 0;
        robot.w_req = 0;
      }
      robot.setRobotVW(robot.v_req, robot.w_req);

    } else if (state == 102) {  // Option for remote PID control (The remote commands set w1ref and w2ref)
      robot.control_mode = cm_pid;
    

    } else if (state == 200) {  // Direct stop (works even if the PID is unstable)
      robot.control_mode = cm_voltage;
      robot.u1 = 0;
      robot.u2 = 0;

    } else if (state == 201) {  // Option for remote tests (The remote commands set u_req and u2_req)
      robot.control_mode = cm_voltage;
      robot.u1 = robot.u1_req;
      robot.u2 = robot.u2_req;

    } else if (state == 203) {
      robot.send_command("err", "state 203");
      robot.send_command("msg", "state 203");
    }    
  };  
};

main_fsm_t main_fsm;


void init_control(robot_t& robot)
{
  robot.pfsm = &main_fsm;
  main_fsm.force_state(200);
  state_machines.register_state_machine(&main_fsm);
  state_machines.register_state_machine(&LED_fsm);
  
}

void control(robot_t& robot)
{
  // Speed up the blink rate if we have WiFi connected
  if(WiFi.connected()) {
    LED_fsm.rate = 0.6;
  }

  robot.control_mode = cm_kinematics;
  state_machines.step();
}
