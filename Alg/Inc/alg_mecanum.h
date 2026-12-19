#ifndef CHASSIS_CONTROL_ALG_MECANUM_H
#define CHASSIS_CONTROL_ALG_MECANUM_H

//麦轮解算输出结构体：存放算出来的四个轮子的目标转速
typedef struct {
    float lf;   //左前轮
    float lb;   //左后轮
    float rb;   //右后轮
    float rf;   //右前轮
}Mecanum_Wheel_Speed_t;

void Mecanum_Calculate(float vx,float vy,float vw,float max_wheel_speed,Mecanum_Wheel_Speed_t *speed);

#endif //CHASSIS_CONTROL_ALG_MECANUM_H
