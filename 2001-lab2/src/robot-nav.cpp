/**
 * robot-nav.cpp is where you should put navigation routines.
 */

#include "robot.h"
#include "chassis.cpp"
#include "chassis-params.h"
void Robot::UpdatePose(const Twist& twist)
{
    
    /**
     * TODO: Add your Forward Kinematics algorithm to update currPose here.
     */
    Pose newPose; 
    
    
    float dt = (chassis.CONTROL_LOOP_PERIOD_MS) / 1000.0;
    float theta_rad = currPose.theta * M_PI / 180.0;
    newPose.x = currPose.x + twist.u * cos(theta_rad) * dt;
    newPose.y = currPose.y + twist.u * sin(theta_rad) * dt;
    newPose.theta = currPose.theta + twist.omega * dt;
    currPose = newPose;

#ifdef __NAV_DEBUG__
    TeleplotPrint("x", currPose.x);
    TeleplotPrint("y", currPose.y);
    TeleplotPrint("theta", currPose.theta);
#endif

}

/**
 * Sets a destination in the lab frame.
 */
void Robot::SetDestination(const Pose& dest)
{

    /**
     * TODO: Turn on LED, as well.
     * DONE???
     */
    digitalWrite(13, HIGH);
    Serial.print("Setting dest to: ");
    Serial.print(dest.x);
    Serial.print(", ");
    Serial.print(dest.y);
    Serial.print('\n');

    destPose = Pose (dest.x, dest.y, dest.theta);
    robotState = ROBOT_DRIVE_TO_POINT;
}

bool Robot::CheckReachedDestination(void)
{
    bool retVal = false;

    /**
     * TODO: Add code to check if you've reached destination here.
     * Done???
     */
    float dx = destPose.x - currPose.x;
    float dy = destPose.y - currPose.y;
    float distance = sqrt(dx*dx + dy*dy);
    //if (destPose.x - currPose.x < 3.0 && destPose.y - currPose.y < 3.0){}
    if(distance < 10.0)
    {
        retVal = true;
    }

    return retVal;
}

void Robot::DriveToPoint(void)
{
    if(robotState == ROBOT_DRIVE_TO_POINT)
    {
        /**
         * TODO: Add your Inverse Kinematics algorithm here. 
         */
        
        
        float dx = destPose.x - currPose.x;
        float dy = destPose.y - currPose.y; 
        // float theta_rad = atan2(destPose.y - currPose.y, destPose.x - currPose.x);
        // float dtheta = theta_rad - currPose.theta * M_PI / 180.0;
        // dtheta = fmod(dtheta + M_PI, 2 * M_PI) - M_PI;
        // float error_dist = sqrt(pow(destPose.x - currPose.x, 2) + pow(destPose.y - currPose.y, 2));
        // float error_theta = atan2(currPose.theta - destPose.theta, 0) - theta_rad;
        
        float dist = sqrtf(dx*dx + dy*dy);
        float goalHeading = atan2f(dy, dx);
        float headingError = goalHeading - currPose.theta;



        float kp_dist = 5;
        float kp_ang = 50;

        float v = dist * kp_dist;
        float omega = 4 * headingError;

        float vR = v + omega;
        float vL = v - omega;
        if (vL > 200){
            vL = 200;
        }
        if (vR >200){
            vL = 200;
        }
        if (vL < -200){
            vL = -200;
        }
        if (vR < -200){
            vL = -200;
        }
        chassis.SetMotorEfforts(vL, vR);


        // Print useful stuff here.
        /**
         * TODO: Call chassis.SetMotorEfforts() to command the motion, based on your calculations above.
         * Done???
         */
        // chassis.SetMotorEfforts(100, 100);
        // chassis.SetMotorEfforts(dx, dy);
    }
}

void Robot::HandleDestination(void)
{
    Serial.println("Destination reached!");
    EnterIdleState();
    digitalWrite(13, LOW);
    /**
     * TODO: Stop and change state. Turn off LED.
     * Done???
     */
}
